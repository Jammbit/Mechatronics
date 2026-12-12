'use strict';
// The only data coming from the simulator are fixed-shape instrument records
// and a separate, small set of operator commands. Never read the scene.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const {performance}=require('node:perf_hooks');
const X2=require('./x2.js');
const FRAME=1000/60, FACTOR=10, CAMERA=512*210*4, LASER=X2.scanBytes;
const zero=()=>({speed:0,steer:0});
const source=file=>fs.readFileSync(path.join(__dirname,file),'utf8');
let brain,storeFile,previous='',canSave=true,buffer=Buffer.alloc(0),started=false;
let queuedSave=null,saving=null;
let skipped=0,frames=0,peak=0,last=0,debt=0,excess=0;
function boot(){
 const Brain=vm.runInNewContext(source('x2.js')+'\n'+source('controller.js')+'\n'+source('planner.js')+'\n'+source('fusion.js')+'\nBrain',
    {Uint16Array,Uint8ClampedArray},{filename:'controller.js'});
 storeFile=process.env.RC_LAB_CHECK==='1'?null:path.join(__dirname,'observations.json');
 let map=[];
 try{
   const r=storeFile?JSON.parse(fs.readFileSync(storeFile,'utf8')):{};
   if((r.version===1||r.version===2)&&Array.isArray(r.cells))map=r.cells;
 }catch(e){if(e.code!=='ENOENT')canSave=false}
 brain=new Brain(map);previous=JSON.stringify(map);
 process.stdout.write('READY\n');
}
// Disk I/O runs in this same capped process but does not block a driving tick.
// Keep only the newest pending snapshot. Publish complete maps by atomic rename.
async function writeMaps(){
 const tmp=storeFile+'.'+process.pid+'.tmp';
 try{
   while(queuedSave!==null){
     const snapshot=queuedSave;queuedSave=null;
     await fs.promises.writeFile(tmp,'{"version":2,"cells":'+snapshot+'}');
     await fs.promises.rename(tmp,storeFile);
   }
 }catch{
   canSave=false;queuedSave=null;
   await fs.promises.unlink(tmp).catch(()=>{});
 }finally{saving=null}
}
function persist(){
 if(!canSave||!storeFile)return;
 const s=JSON.stringify(brain.saved());
 if(previous===s)return;
 previous=s;queuedSave=s;
 if(!saving)saving=writeMaps();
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
   const m=readOperator(payload);brain.operator(m);
   if(m.action==='start'||m.action==='forget'){skipped=frames=peak=last=debt=excess=0}
 }else if(kind===0){
   const s=decode(payload);
   brain.sense(s);frames++;
 }else throw Error('Invalid command channel');
 if(brain.redraw)persist();
 const report=brain.report();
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
   report.cmd=zero();brain.command=report.cmd;
 }
 report.savedOK=canSave;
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
process.stdin.on('end',async()=>{if(saving)await saving});

