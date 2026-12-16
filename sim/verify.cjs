'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),os=require('node:os');
const {Brain}=require('../car/controller.js');
const {X2}=require('../car');
const {Rig}=require('./rig.cjs');
const modules=['index','controller','motion','geometry','x2','fusion','planner'];
const source=name=>path.join(__dirname,'../car',name+'.js');
const worker=modules.map(m=>fs.readFileSync(source(m),'utf8')).join('\n');
const copy=v=>JSON.parse(JSON.stringify(v));
function start(b){b.operator({action:'goal',goal:[7,0]})}
assert(!/\b(walls|Rig|sim|boxes|desks|legs|home|contacts|window|document|scene|localStorage)\b/.test(worker.replace(/\/\/.*$/gm,'')));
const records=[];
function course(memory=[],events=false){
 const b=new Brain(memory),r=new Rig();start(b);
 let savedByBox=0;
 for(let k=0;k<1800;k++){
  const before=JSON.stringify(b.report(true));
  if(events){
   if(k===45)assert(r.toggleBox(2.3,4.2));
   if(k===190)r.boxes=[];
   if(k===432)r.lidarOn=false;
   if(k===552)r.lidarOn=true;
  }
  assert.equal(JSON.stringify(b.report(true)),before);
  const m=r.sample();
  assert.deepEqual(Object.keys(m).sort(),m.rangeMM?['gyroZ','rangeMM','ticks','time']:['gyroZ','ticks','time']);
  const cmd=b.sense(m);
  if(events){
   records.push([structuredClone(m),copy(cmd)]);
   if(k===190||k===245){
    const occupied=b.report(true).learned.filter(([x,y])=>x>=1&&x<=1.6&&y>=1.1&&y<=1.7).length;
    if(k===190){savedByBox=occupied;assert(occupied>0)}else assert.equal(occupied,0);
   }
   if(k===500){assert.equal(b.status,'LiDAR timeout');assert.equal(r.speed,0)}
  }
  r.tick(cmd);
  if(b.status==='Arrived'&&r.speed===0)break;
 }
 assert.equal(r.contacts,0);assert.equal(b.status,'Arrived');assert(Math.hypot(r.pose[0]-8,r.pose[1]-2.8)<.20);
 console.log(b.status,Math.round(r.t*100)/100,'s,',b.plans,'plans,',r.contacts,'contacts,',b.saved().length,'saved cells,',savedByBox,'box cells on removal');
 return b;
}
const cold=course(),warm=course(cold.saved());assert(warm.plans<cold.plans);
const changed=course([],true);
// Run a second copy with no neighbouring simulator files or cached imports.
const isolated=fs.mkdtempSync(path.join(os.tmpdir(),'rc-car-'));
try{
 for(const m of modules)fs.copyFileSync(source(m),path.join(isolated,m+'.js'));
 const replay=require(isolated).createCar();
 start(replay);
 for(const [m,u] of records)assert.deepEqual(copy(replay.sense(m)),u);
 const {savedOK,...report}=replay.report(true);
 assert.deepEqual(copy(report),copy(changed.report(true)));
 assert.deepEqual(copy(replay.saved()),copy(changed.saved()));
 console.log('Standalone car matched all',records.length,'commands and final map.');
}finally{fs.rmSync(isolated,{recursive:true,force:true})}
const cr=new Rig(),invalid=new Brain();
start(invalid);const packet=cr.sample(()=>new Uint8ClampedArray(512*210*4));
assert.deepEqual(Object.keys(packet).sort(),['gyroZ','rangeMM','rgba','ticks','time']);
assert.equal(invalid.sense({...packet,truth:[1,2,3]}).speed,0);
assert.equal(invalid.status,'Sensor fault');
const x=new Rig(),y=new Rig();x.boxes.push([2.1,3,.4,.3,.6,true]);y.boxes.push([2.1,3,.4,.3,.6,false]);
assert.deepEqual(x.sample().rangeMM,y.sample().rangeMM);
const still=new Brain(),bench=new Rig();
for(let i=0;i<160;i++){still.sense(bench.sample());bench.tick({speed:0,steer:0})}
assert.equal(still.saved().length,0);
const obscured=new Brain(cold.saved());obscured.operator({action:'manual'});
for(let j=0;j<30;j++)obscured.sense({time:j/10,ticks:0,gyroZ:0,rangeMM:new Uint16Array(X2.count)});
assert.deepEqual(copy(obscured.saved()),copy(cold.saved()));
console.log('Passed input schema, hidden label, stationary, and missing-scan checks.');

// Reproduce a second click near the starting line after arriving on the right.
// Every update uses the motion and range packet. Only the test reads ground truth.
function driveTo(b,r,goal){
 b.operator({action:'goal',goal});
 let departure=null;
 for(let k=0;k<2100;k++){
  const cmd=b.sense(r.sample());
  if(b.status==='Planning')assert.equal(cmd.speed,0);
  r.tick(cmd);
  if(departure===null&&r.speed!==0)departure=k+1;
  if(b.status==='Arrived'&&r.speed===0)break;
 }
 assert.equal(b.status,'Arrived');assert.equal(r.speed,0);assert.equal(r.contacts,0);
 assert(departure!==null&&departure<120,'The new destination did not start a drive');
 assert(Math.hypot(r.pose[0]-1-goal[0],r.pose[1]-2.8-goal[1])<.22);
 return departure;
}
for(const saved of [[],cold.saved()]){
 const b=new Brain(saved),r=new Rig();
 driveTo(b,r,[7,0]);
 for(let i=0;i<60;i++)r.tick(b.sense(r.sample()));
 const n=driveTo(b,r,[.30,-.77]);
 console.log(saved.length?'Saved map':'Fresh map','return departed in',n,'ticks and arrived with no contact.');
}
{
 const b=new Brain(),r=new Rig();
 start(b);r.tick(b.sense(r.sample()));
 assert.equal(b.status,'Planning');
 // A click on a measured wall supersedes the pending plan immediately.
 b.operator({action:'goal',goal:[1.9,0]});
 for(let k=0;k<160;k++){
  const cmd=b.sense(r.sample());
  assert.equal(b.status,'Goal blocked');assert.equal(cmd.speed,0);
  r.tick(cmd);
 }
 assert.equal(b.plans,2,'Repeated an unchanged failed search');
 driveTo(b,r,[1,.2]);
}
{
 const b=new Brain(),r=new Rig();
 assert(r.toggleBox(2.3,4.2));
 b.operator({action:'goal',goal:[1.3,1.4]});
 for(let k=0;k<100;k++){
  r.tick(b.sense(r.sample()));
  assert.equal(b.status,'Goal blocked');assert.equal(r.speed,0);
 }
 assert(r.toggleBox(2.3,4.2));
 for(let k=0;k<700;k++){
  r.tick(b.sense(r.sample()));
  if(b.status==='Arrived'&&r.speed===0)break;
 }
 assert.equal(b.status,'Arrived');assert.equal(r.contacts,0);
}
console.log('Passed goal replacement, blocked destination and automatic retry after clearance.');

