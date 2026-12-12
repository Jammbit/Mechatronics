'use strict';
// Simulator-side transport and host timing policy. This process runs under
// the Windows job. Only decoded instrument readings and operator events cross
// into the portable controller.
const path=require('node:path');
const {performance}=require('node:perf_hooks');
const {createCar,X2}=require('../car');
const FRAME=1000/60, FACTOR=10, CAMERA=512*210*4, LASER=X2.scanBytes;
let car,buffer=Buffer.alloc(0),started=false;
let skipped=0,frames=0,peak=0,last=0,debt=0,excess=0;
function boot(){
 const mapFile=process.env.RC_LAB_CHECK==='1'?null:path.join(__dirname,'observations.json');
 car=createCar({mapFile});
 process.stdout.write('READY\n');
}
function decode(bytes){
 const n=bytes.length-24;
 if(![0,LASER,CAMERA,LASER+CAMERA].includes(n))throw Error('Unexpected measurement shape');
 const s={time:bytes.readDoubleLE(0),ticks:bytes.readDoubleLE(8),gyroZ:bytes.readDoubleLE(16)};
 if(n===LASER||n===LASER+CAMERA){
   s.rangeMM=new Uint16Array(X2.count);
   for(let i=0;i<X2.count;i++)s.rangeMM[i]=bytes.readUInt16LE(24+2*i);
 }
 if(n>=CAMERA)s.rgba=new Uint8ClampedArray(bytes.buffer,bytes.byteOffset+bytes.length-CAMERA,CAMERA);
 return s;
}
function readOperator(payload){
 if(payload.length>128)throw Error('Operator event too long');
 const m=JSON.parse(payload.toString());
 if(m.action==='goal'&&Array.isArray(m.goal)&&m.goal.length===2&&m.goal.every(Number.isFinite))
    return {action:'goal',goal:m.goal};
 if(['start','manual','forget'].includes(m.action))return {action:m.action};
 throw Error('Unknown operator command');
}
function processPacket(kind,payload){
 // The job cap applies to the whole process, including GC, V8 and the transport.
 const start=performance.now();
 if(kind===1){
   const m=readOperator(payload);car.operator(m);
   if(m.action==='start'||m.action==='forget'){skipped=frames=peak=last=debt=excess=0}
 }else if(kind===0){
   const s=decode(payload);
   car.sense(s);frames++;
 }else throw Error('Invalid command channel');
 const report=car.report();
 const held=kind===0&&debt>0;
 const elapsed=performance.now()-start;
 if(kind===0){
   last=elapsed*FACTOR;
   peak=Math.max(peak,last);
   if(last>FRAME)excess++;
   // A single control thread gets 1.667 ms of measured host work per 60 Hz
   // sample. Outstanding work consumes later slots. Reject stale drive commands.
   debt=Math.max(0,debt+last-FRAME);
 }
 const missed=kind===0&&(held||debt>0);
 if(missed){
   skipped++;
   report.cmd=car.brake();
 }
 report.budget={frames,skipped,excess,peak,last,debt,held:missed,
   rss:process.memoryUsage.rss(),heap:process.memoryUsage().heapUsed};
 process.stdout.write(JSON.stringify(report)+'\n');
}
function input(chunk){
 buffer=buffer.length?Buffer.concat([buffer,chunk]):chunk;
 if(!started){
  const idx=buffer.indexOf(10);
  if(idx<0){if(buffer.length>8)throw Error('Missing limit handshake');return}
  if(buffer.subarray(0,idx).toString().trim()!=='RUN')throw Error('Limit handshake refused');
  buffer=buffer.subarray(idx+1);started=true;boot();
 }
 while(buffer.length>=5){
   const n=buffer.readUInt32LE(0);
   if(n>24+CAMERA+LASER)throw Error('Measurement overflow');
   if(buffer.length<5+n)return;
   processPacket(buffer[4],buffer.subarray(5,5+n));buffer=buffer.subarray(5+n);
 }
}
process.stdin.on('data',input);
// Let pending writes finish when the viewer exits.
process.stdin.on('end',async()=>{if(car)await car.flush()});

