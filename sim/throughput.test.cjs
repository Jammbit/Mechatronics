'use strict';
const assert=require('node:assert/strict');
const {scannerFeed,x4ProDecoder}=require('../car/monitor/serial.js');

// One complete X4 Pro revolution. Include a missing return and one flagged
// reflection so the transport rate and valid return count must differ.
function sweep(count){
 const packets=[];
 for(let i=0;i<count;){
  const n=i===0?1:Math.min(40,count-i);
  const angle=j=>Math.round(j*360*64/count)*2+1;
  const words=[0x55aa,n*256+(i===0?1:0),angle(i),angle(i+n-1),0];
  for(let j=i;j<i+n;j++){
   const a=j*2*Math.PI/count;
   const mm=Math.round(Math.min(1800/Math.abs(Math.cos(a)),1000/Math.abs(Math.sin(a))));
   words.push(j===0?0:mm*4+(j===1?2:0));
  }
  words[4]=words.reduce((a,b)=>a^b,0);
  const bytes=Buffer.alloc(words.length*2);
  words.forEach((v,j)=>bytes.writeUInt16LE(v,j*2));
  packets.push(bytes);
  i+=n;
 }
 return Buffer.concat(packets);
}

for(const hz of [6,10,12]){
 const seconds=30,feed=scannerFeed(),turns=new Map();
 let delivered=0,samples=0;
 const decode=x4ProDecoder(points=>{
  samples+=points.length;
  feed.receive(points,delivered/hz);
  const r=feed.telemetry(delivered/hz);
  assert.equal(r.scans,++delivered);
  assert.equal(r.cloud.length,points.length-2);
  if(delivered>hz){
   assert(Math.abs(r.rates.hz-hz)<.001);
   assert(Math.abs(r.rates.samplesPerSecond-5000)<1);
  }
 });
 const start=performance.now();
 for(let i=0;i<seconds*hz;i++){
  const n=Math.floor((i+1)*5000/hz)-Math.floor(i*5000/hz);
  if(!turns.has(n))turns.set(n,sweep(n));
  const bytes=turns.get(n);
  for(let j=0;j<bytes.length;j+=64)decode(bytes.subarray(j,j+64));
 }
 // The next start packet closes the last sweep.
 decode(turns.values().next().value.subarray(0,12));
 assert.equal(delivered,seconds*hz);
 assert.equal(samples,seconds*5000);
 const last=feed.telemetry((delivered-1)/hz);
 assert(last.learned.length>80);
 assert.equal(last.travel,0);
 assert.equal(feed.telemetry(seconds+1).rates,null);
 feed.resetMap();
 assert.equal(feed.telemetry().rates,null);
 console.log(hz+' Hz:',delivered,'sweeps,',samples,'samples in',Math.round(performance.now()-start),'ms of host processing');
}

// Dense rays on nearby surfaces still need a usable span for line fitting.
{
 const feed=scannerFeed();
 const near=Array.from({length:834},(_,i)=>{
  const a=2*Math.PI*i/834;
  return [360*i/834,Math.round(Math.min(250/Math.abs(Math.cos(a)),188/Math.abs(Math.sin(a))))];
 });
 for(let i=0;i<=24;i++)feed.receive(near,i/6);
 const r=feed.telemetry(4);
 assert.equal(r.sources.travel,'lidar');
 assert.equal(r.cloud.length,834);
 assert(r.learned.length>16);
}

// Report a missing sweep instead of assuming the rated rate. A new
// connection or a long gap must collect fresh timing evidence.
const f=scannerFeed(),empty=Array.from({length:500},()=>[0,0]);
for(let i=0;i<=20;i++)if(i!==10)f.receive(empty,i/10);
assert.deepEqual(f.telemetry(2).rates,{hz:9.5,samplesPerSecond:4750});
f.receive(empty,6);
assert.equal(f.telemetry(6).rates,null);
