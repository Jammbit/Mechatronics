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

// A parked scanner facing a short diagonal, a side wall and a few scattered
// objects. Missing returns, shifting bearings and an occasional crossing.
const surfaces=[[-1.6,.2,1,1.1],[-1.6,-.65,-1.6,.2],
 [-.95,-.95,-.85,-.76],[.51,-.34,.55,-.21],[.4,.04,.4,.1],[2.1,-.6,2.1,.5]];
function sparse(i,noise=70,obstacle){
 const shift=(i%83-41)*.025;
 const panel=obstacle??(i%83<34?[shift,.21,shift+.2,.28]:null);
 const walls=panel?[...surfaces,panel]:surfaces;
 const phase=random(),samples=[];
 for(let j=0;j<400;j++){
  const bearing=(j+phase)*.9,angle=-bearing*Math.PI/180;
  const d=rayDistance(0,0,Math.cos(angle),Math.sin(angle),walls);
  const hit=Number.isFinite(d)&&random()>.24;
  const mm=hit?Math.round(1000*d+noise*(random()-.5)):0;
  samples.push([bearing,mm]);
 }
 return samples;
}
{
 seed=34;
 const f=scannerFeed('A1M8');
 let r,tracked=0;
 for(let i=0;i<2240;i++){
  f.receive(sparse(i),i*.17);
  r=f.telemetry(i*.17);
  if(r.sources.travel)tracked++;
  assert.deepEqual(r.est,[0,0,0]);
 }
 assert(tracked>2200);
 assert.equal(r.travel,0);
 assert.equal(r.trail.length,1);
 assert(r.learned.length>40&&r.learned.length<90);
 const geometry=wallGeometry(r);
 assert(geometry.segments.some(([x,y,u,v,saved])=>
  saved&&Math.hypot(x-u,y-v)>2.6&&Math.abs((v-y)/(u-x)-.9/2.6)<.02));
 assert.deepEqual(wallGeometry({...r,learned:r.learned.slice().reverse()}),geometry);
 console.log(r.scans,'sparse sweeps with crossings,',r.learned.length,'cells,',geometry.segments.length,'segments, travel',r.travel,'m');
}

// A moving panel close to a parked scanner can account for most of the
// returns. It must not drag the room with it, even when it moves in depth.
for(const noise of [10,30,70]){
 seed=34;
 const f=scannerFeed('A1M8');
 for(let i=0;i<=400;i++){
  const y=.26+.09*Math.sin(i*.7);
  f.receive(sparse(i,noise,[-.34,y,.34,y+.02]),i*.17);
 }
 const r=f.telemetry(68);
 assert.deepEqual(r.est,[0,0,0]);
 assert.equal(r.travel,0);
 assert(r.learned.length>10);
}

// Separated features can be on the same side of the scanner. Only the
// front 100 degrees of a rectangular room have usable returns here.
{
 const f=scannerFeed('A1M8');
 for(let i=0;i<40;i++){
  const scan=Array.from({length:100},(_,j)=>{
   const a=(j-50)*Math.PI/180;
   return [(j+310)%360,1000*Math.min((2+.02*i)/Math.cos(a),1.4/Math.abs(Math.sin(a)))];
  });
  f.receive(scan,i*.17);
 }
 assert(Math.abs(f.telemetry(39*.17).est[0]+.78)<.03);
}

// Adjacent parallel surfaces have no supporting returns between their tips.
{
 const wall=Array.from({length:20},(_,i)=>[i*.1,0]);
 const learned=wall.concat(wall.map(([x])=>[x,.12]));
 const {segments}=wallGeometry({local:true,cellSize:.1,learned,recent:[]});
 assert.equal(segments.length,2);
 assert(segments.every(([x,y,u,v])=>Math.abs(y-v)<1e-8&&Math.abs(x-u)>1.8));
}

for(const model of ['X4PRO','A1M8','X2']){
 seed=34;
 const f=scannerFeed(model);
 let r;
 // Changes below the single-sweep noise floor still accumulate against
 // the parked reference. Move 30 cm and turn 0.15 rad over 150 sweeps.
 for(let i=0;i<=150;i++)r=turn(f,i,{x:-.002*i,a:.001*i,count:176,noise:40});
 assert(!r.fixed&&Math.abs(r.travel-.3)<.04);
 assert(Math.hypot(r.est[0]+.3,r.est[1])<.04&&Math.abs(r.est[2]-.15)<.04);
 const {est,travel,trail}=r;
 const length=trail.length;
 f.setFixed(true);
 for(let i=151;i<=175;i++){
  f.motion({ticks:i*25,gyroZ:1},i*.17-.03);
  r=turn(f,i,{walls:[[1,-2,1,2]]});
  assert.deepEqual(r.est,est);
  assert.equal(r.travel,travel);
  assert.equal(r.trail.length,length);
  assert.deepEqual(r.sources,{rotation:'fixed',travel:'fixed'});
 }
 assert.equal(r.v,0);
 assert.equal(r.yaw,0);
 assert(Math.abs(r.front-1)<.002);
 assert.equal(f.telemetry(31).sources.travel,null);
 f.setFixed(false);
 f.motion({ticks:500000,gyroZ:0},31.02);
 const next=f.telemetry(31.02);
 assert.equal(next.sources.travel,'encoder');
 assert.equal(next.travel,travel);
 assert.deepEqual(next.est,est);
 f.setFixed(true);
 f.resetMap();
 for(let i=0;i<=20;i++)r=turn(f,i,{walls:[[1,-2,1,2]]});
 assert(r.fixed&&r.travel===0&&r.learned.length>25,'fixed scanner should learn even one wall');
 f.setFixed(false);
 r=turn(f,21);
 assert.equal(r.sources.travel,null);
 r=turn(f,22,{x:-.04});
 assert.equal(r.sources.travel,'lidar');
 assert(Math.abs(r.est[0]+.04)<.01);
 console.log(model,'slow motion, fixed scanner and release passed.');
}

for(const model of ['X4PRO','A1M8','X2']){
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
