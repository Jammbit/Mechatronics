'use strict';
const assert=require('node:assert/strict');
const {x2Decoder,x4ProDecoder,rplidarDecoder,scannerFeed,readScanner}=require('../car/monitor/serial.js');

// X2 single-channel start packet and a turn spanning the 360-degree wrap.
const start=Buffer.from('AA55010153AE53AEAB540000','hex');
function packet(first,last,distances,flags=[]){
 const words=[0x55aa,distances.length<<8,first*128+1,last*128+1,0,...distances.map((d,i)=>d*4+(flags[i]??0))];
 words[4]=words.reduce((a,v)=>a^v,0);
 const bytes=Buffer.alloc(2*words.length);
 words.forEach((v,i)=>bytes.writeUInt16LE(v,2*i));
 return bytes;
}
const scan=packet(358,2,[1000,2000,1000]);
const garbage=Buffer.from([0x99,0xaa,0,0x55]);
const corrupt=Buffer.from(scan);
corrupt[10]^=1;
const decoded=[];
const decode=x2Decoder(turn=>decoded.push(turn));
for(const part of [garbage,scan,start,corrupt,start,scan])decode(part);
assert.equal(decoded.length,0);
for(const byte of start)decode(Uint8Array.of(byte));
assert.equal(decoded.length,1);
assert.deepEqual(decoded[0].map(p=>p[1]),[0,1000,2000,1000]);
assert(Math.abs(decoded[0][1][0]-351.2378)<.001);
assert(Math.abs(decoded[0][3][0]-355.2378)<.001);
const feed=scannerFeed('X2');
assert.equal(feed.telemetry().model,'X2');
assert.equal(feed.telemetry().sampleAgeMs,null);
assert.deepEqual(feed.telemetry().cloud,[]);
assert.equal(feed.sensors().motion,null);
feed.receive(decoded[0]);
const frame=feed.telemetry();
assert.equal(frame.front,1);
assert.equal(frame.cloud.length,3);
assert.equal(frame.v,undefined);
assert.equal(frame.ticks,undefined);
feed.receive([[90,500],[0,8000]]);
assert.equal(feed.telemetry().front,null);
assert.equal(feed.telemetry().cloud.length,1);
assert.equal(feed.telemetry().cloud[0][1],-.5);
console.log('X2 framing, checksum, partial packets, angles and scanner-only telemetry passed.');

// The X4 Pro starts streaming without a command. Ignore boot messages and
// discard the damaged turn. The next complete turn covers all four flags.
const x4Packet=packet(358,2,[1000,9000,500,600,10000],[0,1,2,3,0]);
const x4Bytes=Buffer.concat([garbage,start,corrupt,start,x4Packet,start]);
const x4Turns=[],readX4=x4ProDecoder(turn=>x4Turns.push(turn));
for(const byte of x4Bytes)readX4(Uint8Array.of(byte));
assert.equal(x4Turns.length,1);
assert.deepEqual(x4Turns[0].map(p=>p[1]),[0,1000,9000,0,0,10000]);
assert.equal(x4Turns[0][1][0],decoded[0][1][0]);
const x4=scannerFeed();
assert.equal(x4.telemetry().model,'X4PRO');
const page=require('node:fs').readFileSync(require.resolve('../car/Car Monitor.html'),'utf8');
assert.match(page,/<option value="X4PRO" selected>YDLIDAR X4 Pro<\/option>/);
x4.receive(x4Turns[0]);
assert.equal(x4.telemetry().front,1);
assert.equal(x4.telemetry().cloud.length,3);
x4.receive([[0,119],[1,120],[2,8000],[3,10000],[4,10001]]);
assert.deepEqual(x4.telemetry().cloud.map(p=>p[2]),[.12,8,10]);
assert.throws(()=>feed.resetMap(x4.saveMap()),/scanner model/);
console.log('X4 Pro default, packet recovery, interference flags, range and map separation passed.');

// A1M8 standard SCAN response. Split across every possible byte boundary,
// including within the descriptor and between the sync and angle bits.
const descriptor=Buffer.from('a55a0500004081','hex');
const first=Buffer.from('3d0100a00f','hex');
const rest=Buffer.from('3e012d007d 3e415a80bb 0201870000 3ec1b3a10f'.replaceAll(' ',''),'hex');
const expected=[[0,1000],[90,8000],[180.5,12000],[270,0],[359.5,1000.25]];
const reply=Buffer.concat([descriptor,rest,first,rest,first]);
for(let i=0;i<=reply.length;i++){
 const turns=[];
 const read=rplidarDecoder(points=>turns.push(points));
 read(Buffer.concat([garbage,first,rest,first,descriptor.subarray(0,5)]));
 read(reply.subarray(0,i));
 read(reply.subarray(i));
 assert.deepEqual(turns,[expected]);
}
const a1=scannerFeed('A1M8');
const read=rplidarDecoder(a1.receive);
for(const byte of reply)read(Uint8Array.of(byte));
assert.equal(a1.telemetry().model,'A1M8');
assert.equal(a1.telemetry().front,1);
assert.equal(a1.telemetry().cloud.length,4);
assert.equal(a1.telemetry().cloud[1][1],-8);
assert.equal(a1.telemetry().cloud[2][2],12);
assert.deepEqual(a1.sensors().scan.points,expected);
// Broken sync bits, cleared check bit, impossible bearing and an inserted
// byte each invalidate the current sweep. Recover at the next full turn.
for(const bad of ['3f01000000','3e00000000','3e01b40000','ff']){
 const before=a1.telemetry().scans;
 read(Buffer.concat([rest,Buffer.from(bad,'hex'),rest,first]));
 assert.equal(a1.telemetry().scans,before);
 read(Buffer.concat([rest,first]));
 assert.equal(a1.telemetry().scans,before+1);
 assert.deepEqual(a1.sensors().scan.points,expected);
}
a1.receive([[0,149.75],[0,12000.25],[90,150]]);
assert.equal(a1.telemetry().front,null);
assert.equal(a1.telemetry().cloud.length,1);
console.log('A1M8 framing, resynchronization, angular resolution and distances passed.');

async function portTest(model,bytes,expectedEvents,expectedTurn){
 const events=[],abort=new AbortController(),turns=[];
 const port={
  async open(settings){events.push(settings.baudRate)},
  async setSignals({dataTerminalReady}){events.push(dataTerminalReady)},
  readable:new ReadableStream({start(c){c.enqueue(bytes)}}),
  writable:new WritableStream({write(b){events.push(Buffer.from(b).toString('hex'))}}),
  async close(){
   assert(!this.readable.locked&&!this.writable.locked);
   events.push('closed');
  }
 };
 const timeout=setTimeout(()=>abort.abort(),3000);
 try{
  await readScanner(port,model,turn=>{turns.push(turn);abort.abort()},assert.fail,abort.signal);
 }finally{clearTimeout(timeout)}
 assert.deepEqual(events,expectedEvents);
 assert.deepEqual(turns,[expectedTurn]);
}
async function testPorts(){
 await portTest('X4PRO',x4Bytes,[128000,false,true,'closed'],x4Turns[0]);
 await portTest('X2',Buffer.concat([start,scan,start]),[115200,true,false,'closed'],decoded[0]);
 await portTest('A1M8',reply,[115200,false,'a525','a520','a525',true,'closed'],expected);
 const busy={async open(){throw new DOMException('Port busy','NetworkError')}};
 await assert.rejects(readScanner(busy,'A1M8',assert.fail,assert.fail,new AbortController().signal),
  /Cannot open USB port/);
 const cancel=new AbortController(),events=[];
 const slowPort={
  async open(){cancel.abort()},
  async setSignals({dataTerminalReady}){events.push(dataTerminalReady)},
  async close(){events.push('closed')}
 };
 await readScanner(slowPort,'A1M8',assert.fail,assert.fail,cancel.signal);
 assert.deepEqual(events,[true,'closed']);
 console.log('USB startup, motor polarity, scan commands, cancellation and port release passed.');
}
testPorts().catch(err=>{console.error(err);process.exitCode=1});
