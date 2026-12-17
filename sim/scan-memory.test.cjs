'use strict';
// Exercise the direct scanner viewer. No odometry or scene metadata is
// passed to the feed, only the angles, ranges and scan times.
const assert=require('node:assert/strict');
const {scannerFeed}=require('../car/monitor/serial.js');
const {wallGeometry}=require('../car/monitor/map.js');
const {rayDistance}=require('./demo.js');
const room=[[-2,-1.4,2,-1.4],[2,-1.4,2,1.4],[2,1.4,-2,1.4],[-2,1.4,-2,-1.4],[.65,-.85,1.4,.9]];
let seed=34;
function random(){
 seed=seed*16807%2147483647;
 return seed/2147483647;
}
function sweep({x=0,y=0,a=0,walls=room,count=360,noise=3}={}){
 return Array.from({length:count},(_,i)=>{
  const bearing=(i+random()*.22)*360/count,angle=a-bearing*Math.PI/180;
  const d=rayDistance(x,y,Math.cos(angle),Math.sin(angle),walls);
  return [bearing,Number.isFinite(d)?Math.round(d*1000+noise*(random()-.5)):0];
 });
}
function turn(feed,i,scene){
 const time=i*.17;
 feed.receive(sweep(scene),time);
 return feed.telemetry(time);
}

// Sparse stationary sweeps with bearing and distance jitter must not paint
// duplicate rooms as noise accumulates. Confirm a diagonal vector remains.
{
 const f=scannerFeed('A1M8');
 let r;
 for(let i=0;i<1177;i++){
  r=turn(f,i,{count:176,noise:15});
  if(i===10){assert(r.recent.length>90);assert.equal(r.learned.length,0)}
  if(i===16)assert(r.learned.length>90);
 }
 assert(r.learned.length>100&&r.learned.length<150);
 assert(r.travel<.03&&Math.abs(r.est[2])<.01);
 assert(wallGeometry(r).segments.some(([x,y,u,v,saved])=>
  saved&&Math.hypot(x-u,y-v)>1&&Math.abs((u-x)/(v-y)-.75/1.75)<.05));
 console.log(r.scans,'stationary A1M8 sweeps,',r.learned.length,'permanent cells, travel',r.travel,'m');
}

for(const model of ['A1M8','X2']){
 const feed=scannerFeed(model);
 let r;
 const panel=[.5,-.2,.5,.2],closer=[.32,-.2,.32,.2];
 const front=frame=>frame.learned.filter(([x,y])=>Math.abs(x-.5)<.02&&Math.abs(y)<.21).length;
 for(let i=0;i<20;i++)r=turn(feed,i);
 assert(r.learned.length>100);
 // A crossing object must not leave a line of permanent cells.
 for(let i=20;i<45;i++){
  const y=(i-32)*.06;
  r=turn(feed,i,{walls:[...room,[.5,y-.1,.5,y+.1]]});
  assert.equal(front(r),0);
 }
 for(let i=45;i<65;i++)r=turn(feed,i,{walls:[...room,panel]});
 assert(front(r)>=4);
 const count=front(r);
 for(let i=65;i<73;i++)r=turn(feed,i,{walls:[...room,closer]});
 assert.equal(front(r),count,'occluded surface lost');
 for(let i=73;i<76;i++)r=turn(feed,i);
 assert.equal(front(r),count,'a beam was counted more than once per scan');
 r=turn(feed,76);
 assert.equal(front(r),0);
 assert(r.cleared>=count);
 const before=r.learned;
 for(let i=77;i<95;i++)r=turn(feed,i,{walls:[[1,-3,1,3]]});
 assert(!r.sources.travel);
 assert.deepEqual(r.learned,before,'unreliable motion changed the map');
 feed.receive([],18);
 r=feed.telemetry(19);
 assert.deepEqual(r.learned,before);
 assert.deepEqual(r.recent,[]);
 assert.deepEqual(r.cloud,[]);

 // After a tracking gap, promotion must start from fresh evidence.
 feed.resetMap();
 for(let i=0;i<10;i++)turn(feed,i);
 for(let i=20;i<26;i++)r=turn(feed,i);
 assert.equal(r.learned.length,0);
 // The scanner moves and turns. Long walls stay in the launch frame.
 feed.resetMap();
 for(let i=0;i<=42;i++)r=turn(feed,i,{x:-.02*i,a:.009*i});
 assert(Math.abs(r.est[0]+.84)<.05&&Math.abs(r.est[2]-.378)<.025);
 assert(r.learned.filter(([x])=>Math.abs(x+2)<.04).length>20);
 const saved=JSON.parse(JSON.stringify(feed.saveMap()));
 const restored=scannerFeed(model);
 restored.resetMap(saved);
 assert.deepEqual(restored.telemetry().learned,saved.learned);
 assert.throws(()=>restored.resetMap({...saved,learned:[[0,NaN]]}));
 assert.throws(()=>restored.resetMap({...saved,model:'unknown'}));
 assert.deepEqual(restored.saveMap(),saved,'invalid import replaced a good map');
 const resumed=turn(restored,0,{x:-.84,a:.378});
 assert(Math.hypot(resumed.est[0]-r.est[0],resumed.est[1]-r.est[1])<1e-8);
 restored.resetMap();
 assert.equal(restored.telemetry().learned.length,0);
 assert.deepEqual(restored.telemetry().est,[0,0,0]);
 console.log(model,'crossing, occlusion, clearing, tracking gaps, movement, reload and reset passed.');
}
