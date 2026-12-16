'use strict';
// The course and true pose are used only to make samples and score the drive.
const assert=require('node:assert/strict');
const {createDemo,course,rayDistance}=require('./demo.js');
const {wallGeometry}=require('../car/monitor/map.js');
const {DEG,RES,offset,distance,ARRIVAL_RADIUS}=require('../car/geometry.js');

// Independent point-to-segment check with the simulator's four body discs.
function gap([x,y],[ax,ay,bx,by]){
 const dx=bx-ax,dy=by-ay;
 const u=Math.max(0,Math.min(1,((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy)));
 return Math.hypot(x-ax-u*dx,y-ay-u*dy);
}
function clearance(pose,walls){
 let closest=Infinity;
 for(const x of [0,.09,.18,.27]){
  const centre=offset(pose,x);
  for(const wall of walls)closest=Math.min(closest,gap(centre,wall)-.15);
 }
 return closest;
}

const diagonal=[1,-1,3,1],back=[5,-1,5,1];
for(const segment of [diagonal,[3,1,1,-1]]){
 assert.equal(rayDistance(0,0,1,0,[back,segment]),2);
 assert.equal(rayDistance(0,0,1,0,[segment,back]),2);
 assert.equal(rayDistance(0,1,1,0,[segment]),3); // Endpoint
 assert.equal(rayDistance(0,2,1,0,[segment]),Infinity); // Beyond segment
 assert.equal(rayDistance(0,0,-1,0,[segment]),Infinity);
 assert.equal(rayDistance(0,0,Math.SQRT1_2,Math.SQRT1_2,[segment]),Infinity);
}
assert.equal(rayDistance(0,0,1,0,[[4,0,2,0]]),2);

// These are the same vector strokes drawn on the Pi with LiDAR toggled off.
function strokes(learned,recent=[],points=[]){
 return wallGeometry({learned,recent,points,cellSize:RES});
}
for(const degrees of [5,15,30,45,60,75,85,-5,-15,-30,-45,-60,-75,-85]){
 const a=degrees*DEG;
 const samples=Array.from({length:31},(_,i)=>[.031+i*.08*Math.cos(a),.019+i*.08*Math.sin(a)]);
 for(const legacy of [false,true]){
  const points=legacy?samples.map(p=>p.map(v=>RES*Math.round(v/RES))):samples;
  const {segments,dots}=strokes(points);
  assert.equal(dots.length,0);
  assert.equal(segments.length,1,'Fragmented wall at '+degrees+' degrees');
  const [x,y,u,v]=segments[0];
  assert(Math.hypot(u-x,v-y)>2.2);
  assert(Math.abs((u-x)*Math.sin(a)-(v-y)*Math.cos(a))<(legacy?.14:1e-6));
 }
}
const line=Array.from({length:21},(_,i)=>[i*RES,i*RES]);
const split=strokes(line.slice(0,10),line.slice(10)).segments;
assert.equal(split.length,2);
assert.deepEqual(split[0].slice(2,4),split[1].slice(0,2));
assert.notEqual(split[0][4],split[1][4]);
assert(gap([0,0],split.find(s=>s[4]))<1e-8);
const doorway=strokes(line.slice(0,9).concat(line.slice(12))).segments;
assert.equal(doorway.length,2);
assert(doorway.every(s=>gap([1,1],s)>.25));
const corner=strokes(line.concat(line.slice(1).map(([x,y])=>[2+x,2-y]))).segments;
assert.equal(corner.length,2);
assert(corner.every(s=>gap([2,2],s)<1e-8));
const posts=[[0,0],[.1,.1]];
assert.equal(strokes(posts,[],posts).dots.length,2);
console.log('Measured and stored wall angles, colour changes, doorway, corner and posts passed.');

const room=course.slice(0,4),goal=[5.9,0];
function drive(walls,target=goal){
 const d=createDemo({walls,goal:target});
 let closest=Infinity;
 for(let i=0;i<1200;i++){
  d.step();
  closest=Math.min(closest,clearance(d.pose,walls));
  assert(closest>0,'Body contact at tick '+i+' on '+JSON.stringify(walls));
  if(d.car.report().status==='Arrived'){
   assert(distance(d.pose,target)<ARRIVAL_RADIUS);
   return closest;
  }
 }
 assert.fail('Did not arrive on '+JSON.stringify(walls));
}
let minimum=Infinity;
for(const degrees of [5,15,30,45,60,75,85]){
 for(const sign of [-1,1]){
  const a=sign*degrees*DEG,dx=Math.cos(a)*1.15,dy=Math.sin(a)*1.15;
  const segment=[2.8-dx,-dy,2.8+dx,dy];
  minimum=Math.min(minimum,drive([...room,segment]));
 }
}
console.log('14 angled detours passed. Minimum simulated body clearance:',minimum.toFixed(3),'m');

// The same diagonal partition, first solid, then split at two different widths.
const partition=[1.25,-2.5,3.75,2.5];
function opening(width){
 const x=width/(2*Math.sqrt(5)),y=2*x;
 return [...room,[1.25,-2.5,2.5-x,-y],[2.5+x,y,3.75,2.5]];
}
for(const [walls,target,status] of [
 [[...room,partition],goal,'No clear route'],
 [[...room,partition],[2.5,0],'Goal blocked'],
 [opening(.25),goal,'No clear route']
]){
 const d=createDemo({walls,goal:target});
 for(let i=0;i<90;i++){
  d.step();
  assert.equal(d.car.report().cmd.speed,0);
 }
 assert.equal(d.car.report().status,status);
}
drive(opening(1.1));
console.log('Sealed partition, blocked goal, 25 cm gap and 1.1 m doorway passed.');

// The slalom initially occludes part of the second diagonal. It must be
// discovered and avoided, and the first must survive the grazing pass.
const demo=createDemo();
for(let i=0;i<=360;i++){
 demo.step();
 if(i%10)continue;
 const frame=demo.car.snapshot({measured:true});
 const {segments}=strokes(frame.learned,frame.recent,frame.points);
 // Check the entire visible portion, including while grazing the first wall.
 for(const [x,y,u,v] of i<300?[course[4]]:course.slice(4,6)){
  for(let j=2;j<=98;j++){
   const p=[x+(u-x)*j/100,y+(v-y)*j/100];
   assert(segments.some(s=>gap(p,s)<.022),'Missing surface at '+p+' on tick '+i);
  }
 }
}
const state=demo.car.snapshot();
for(let i=0;i<=15;i++){
 const p=[1.1+i*RES,-1.2+i*RES];
 assert(state.learned.some(cell=>distance(cell,p)<RES*.75),'Lost diagonal cell at '+p);
}
drive(course,[6.15,.55]);
drive(course.map(([x,y,u,v])=>[x,-y,u,-v]),[6.15,-.55]);

// Real through-rays from the open room must still clear a removed wall.
const removable=[2,-1,4,1],walls=[...room,removable];
const moving=createDemo({walls,goal});
for(let i=0;i<90;i++)moving.step();
const hits=()=>moving.car.snapshot().learned.filter(p=>gap(p,removable)<RES);
assert(hits().length>10);
walls.pop();
for(let i=0;i<50;i++)moving.step();
assert.equal(hits().length,0);
console.log('Both slaloms, grazing retention and diagonal wall removal passed.');
