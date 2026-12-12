'use strict';
// Deterministic mechanics, observability and closed-loop regression tests.
// The test harness can read truth for scoring. Brain runs in a separate context.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const load=names=>names.split(' ').map(n=>fs.readFileSync(path.join(__dirname,n+'.js'),'utf8')).join('\n');
const X2=require('./x2.js');
const Rig=vm.runInNewContext(load('x2 plant physics')+'\nRig',{Uint16Array});
const {Brain,ScanTracker}=vm.runInNewContext(load('x2 controller planner fusion')+'\n;({Brain,ScanTracker})',{Uint16Array,Uint8ClampedArray});
const rad=Math.PI/180;
{
 const loose=new Rig({play:6,disturbance:0}),tight=new Rig({play:0,disturbance:0});
 const hold=deg=>{
  for(let k=0;k<10;k++)for(const r of [loose,tight])r.tick({speed:0,steer:deg*rad});
  assert(Math.abs(tight.steer/rad-deg)<1e-6);
  return Math.round(loose.steer/rad*100)/100;
 };
 assert.equal(hold(12),9);
 assert.equal(hold(8),9);   // shaft has reversed, linkage has not
 assert.equal(hold(6),9);   // gap taken up
 assert.equal(hold(4),7);   // wheels now follow
 assert.equal(hold(9),7);
 assert.equal(hold(11),8);
 assert.equal(loose.wheels[0],0);
 const a=new Rig(),b=new Rig();
 a.triggerSlip();
 assert.deepEqual(a.sample(),b.sample(),'The disturbance must not appear as a sensor flag');
 for(let i=0;i<100;i++){
  for(const car of [a,b])car.tick({speed:.58,steer:0});
 }
 assert(Math.hypot(a.pose[0]-b.pose[0],a.pose[1]-b.pose[1])>.025);
 assert(Math.abs(b.pose[1]-2.8)>.01,'Expected steering pull with no feedback');
 console.log('Verified steering reversals, uncommanded drift and hidden traction loss.');
}
{
 // No features, a single plane, and a large time gap must leave odometry alone.
 const tracker=new ScanTracker(),wall=new Uint16Array(X2.count).fill(X2.maxMM);
 for(let k=-38;k<=38;k++)wall[(k+X2.count)%X2.count]=Math.round(1100/Math.cos(k*X2.step));
 const pose=[.02,.01,.001];
 tracker.update(wall,[0,0,0],0);
 assert.equal(tracker.update(wall,pose,.14),pose);
 assert.equal(tracker.update(new Uint16Array(X2.count),[.04,.02,0],.28)[0],.04);
 assert.equal(tracker.update(wall,pose,1),pose);
 assert.equal(tracker.corrections,0);
 console.log('Verified fallback for weak geometry, missing returns and stale sweeps.');
}
const full=process.argv.includes('--sweep');
const settings=full?[[0,0],[4,.6],[6,1],[8,1.25],[10,1.5]]:[[6,1],[10,1.5]];
const seeds=full?[42,11,9,78,1,3,18,37]:[42];
let completed=0;
for(const [play,disturbance] of settings){
 let base=0,fused=0,count=0,worst=0,peakTrim=0,corrections=0;
 for(const seed of seeds){
  let memory=[];
  for(const mode of ['fresh','saved','changing']){
   const b=new Brain(mode==='saved'?memory:[]),r=new Rig({play,disturbance,seed});
   const goals=mode==='changing'?[[7,0]]:[[7,0],[.30,-.77]];
   for(let j=0;j<goals.length;j++){
    if(j)for(let i=0;i<60;i++)r.tick(b.sense(r.sample()));
    const goal=goals[j],scenario=JSON.stringify({play,disturbance,seed,mode,goal});
    b.operator({action:'goal',goal});
    for(let k=0;k<2600;k++){
     if(mode==='saved'&&(j?[300,620]:[90,410,670]).includes(k))r.triggerSlip();
     if(mode==='changing'){
      if(k===45)assert(r.toggleBox(2.3,4.2));
      if(k===190)r.boxes=[];
      if(k===432)r.lidarOn=false;
      if(k===552)r.lidarOn=true;
     }
     const m=r.sample(),cmd=b.sense(m);
     const score=p=>Math.hypot(p[0]+1-r.pose[0],p[1]+2.8-r.pose[1]);
     const e=score(b.p);base+=score(b.odometer)**2;fused+=e*e;count++;
     peakTrim=Math.max(peakTrim,Math.abs(b.trim));worst=Math.max(worst,e);
     if(b.status==='LiDAR timeout')assert.equal(cmd.speed,0);
     r.tick(cmd);
     assert.equal(r.contacts,0,scenario);
     if(b.status==='Arrived'&&r.speed===0)break;
    }
    assert.equal(b.status,'Arrived',scenario);
    assert.equal(r.speed,0,scenario);
    assert(Math.hypot(goal[0]+1-r.pose[0],goal[1]+2.8-r.pose[1])<.22,scenario);
    completed++;
   }
   if(mode==='fresh')memory=b.saved();
   corrections+=b.tracker.corrections;
  }
 }
 const rmse=value=>(100*Math.sqrt(value/count)).toFixed(2);
 console.log(play+' deg, '+100*disturbance+'% variation | '+seeds.length*5+' legs | position RMSE '+rmse(base)+' cm raw, '+rmse(fused)+' cm corrected | worst '+(worst*100).toFixed(2)+' cm');
 assert(peakTrim>.01&&corrections>25);
 assert(fused<.25*base&&Math.sqrt(fused/count)<.04);
}
console.log('Passed',completed,'legs with no contact.');

