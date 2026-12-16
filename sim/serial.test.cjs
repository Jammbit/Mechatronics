'use strict';
const assert=require('node:assert/strict');
const {x2Decoder,scannerFeed}=require('../car/monitor/serial.js');

// X2 single-channel start packet and a turn spanning the 360-degree wrap.
const start=Buffer.from('AA55010153AE53AEAB540000','hex');
function packet(first,last,distances){
 const words=[0x55aa,distances.length<<8,first*128+1,last*128+1,0,...distances.map(d=>d*4)];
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
const feed=scannerFeed();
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
