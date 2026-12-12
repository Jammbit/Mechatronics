'use strict';
process.env.RC_LAB_CHECK='1';
const {startController}=require('./launch.cjs');
const vm=require('node:vm'),fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {performance}=require('node:perf_hooks');
const {scanBytes}=require('./x2.js');
const {Rig,deskCourse}=vm.runInNewContext(['x2','plant','physics'].map(m=>fs.readFileSync(path.join(__dirname,m+'.js'),'utf8')).join('\n')+'\n;({Rig,deskCourse})',{Uint16Array});
const encode=s=>{
 const buf=Buffer.alloc(24+(s.rangeMM?scanBytes:0)+(s.rgba?430080:0));
 [s.time,s.ticks,s.gyroZ].forEach((x,i)=>buf.writeDoubleLE(x,8*i));
 if(s.rangeMM)Buffer.from(s.rangeMM.buffer).copy(buf,24);
 if(s.rgba)Buffer.from(s.rgba.buffer).copy(buf,s.rangeMM?24+scanBytes:24);
 return buf
};
async function run(){
 const timing=process.argv.includes('--realtime');
 const box=startController();
 const op=(action,goal)=>box.send(1,Buffer.from(JSON.stringify({action,goal})));
 try{
  const limit=await box.ready;
  assert(limit.bytes===2147483648&&limit.slots<=4);
  for(let i=0;i<4;i++){
   const r=new Rig(i===1?{play:10,disturbance:1.5,seed:76}:{});
   if(i===3)r.desks=deskCourse();
   let learned=[];
   let report,peak=0,stopped=false,returnAt=null,departure=null;
   let raw2=0,fused2=0,peakTrim=0;
   const error2=p=>(p[0]+1-r.pose[0])**2+(p[1]+2.8-r.pose[1])**2;
   await op(i===1?'start':'forget');await op('goal',[7,0]);
   const start=performance.now();
   let ms=[];
   for(let k=0;k<(i===1?3200:i===3?2600:2100);k++){
    if(timing){
     const to=start+k*1000/60-performance.now();
     if(to>.5)await new Promise(resolve=>setTimeout(resolve,to));
    }
    if(i<2&&[90,410,670].includes(k))r.triggerSlip();
    if(i===2){
      if(k===45)r.toggleBox(2.3,4.2);
      if(k===190)r.boxes=[];
      if(k===432)r.lidarOn=false;
      if(k===552)r.lidarOn=true;
    }
    const s=r.sample(()=>new Uint8ClampedArray(512*210*4));
    const t0=performance.now();
    report=await box.send(0,encode(s));
    ms.push(performance.now()-t0);
    if(report.learned)learned=report.learned;
    // Evaluate at the packet time, before advancing physics. These scores
    // never pass through encode() or the controller pipe.
    raw2+=error2(report.odometer);fused2+=error2(report.est);
    peakTrim=Math.max(peakTrim,Math.abs(report.trim));
    if(!r.lidarOn&&r.speed===0&&report.status==='LiDAR timeout')stopped=true;
    peak=Math.max(peak,report.budget.rss);
    if(report.budget.held)assert.equal(report.cmd.speed,0);
    r.tick(report.cmd);
    if(returnAt!==null&&departure===null&&r.speed!==0)departure=k-returnAt;
    if(report.status==='Arrived'&&r.speed===0){
     if(i!==1||returnAt!==null)break;
     assert(Math.hypot(r.pose[0]-8,r.pose[1]-2.8)<.22);
     // New destination from the far end. Preserve the car, map and sensor clock.
     returnAt=k;await op('goal',[.30,-.77]);
    }
   }
   ms.sort((a,b)=>a-b);
   const mapped=r.desks.flatMap(d=>d.legs).filter(([x,y])=>
    learned.some(([u,v])=>Math.hypot(1+u-x,2.8+v-y)<.10)).length;
   if(i===3)assert.equal(mapped,8,'Did not retain every desk leg');
   const cm2=total=>+(100*Math.sqrt(total/ms.length)).toFixed(2);
   console.log(JSON.stringify({run:i+1,elapsed:+((performance.now()-start)/1000).toFixed(2),position:r.pose.slice(0,2),
    state:report.status,plans:report.plans,steps:report.budget.frames,overruns:report.budget.excess,
    playDeg:r.play,rawRMSEcm:cm2(raw2),correctedRMSEcm:cm2(fused2),scanCorrections:report.corrections,
    braking:report.budget.skipped,peakRSS:(peak/1048576).toFixed(1),contacts:r.contacts,
    p95ms:ms[Math.floor(ms.length*.95)].toFixed(2),maxms:ms.at(-1).toFixed(2),
    lidarStop:i===2?stopped:undefined,returnDelayTicks:departure??undefined,legsMapped:i===3?mapped:undefined}));
   assert.equal(report.status,'Arrived');assert.equal(r.contacts,0);if(i===2)assert(stopped);
   assert(peakTrim>.01&&report.corrections>25);
   assert(cm2(fused2)<4&&fused2<.25*raw2,'Insufficient correction of measured drift');
   if(i!==1)assert(Math.hypot(r.pose[0]-8,r.pose[1]-2.8)<.22);
   if(i===1){
    assert(departure!==null&&departure<120,'Did not start the return in two simulated seconds');
    assert(Math.hypot(r.pose[0]-1.30,r.pose[1]-2.03)<.22,'Missed the return destination');
   }
  }
 }finally{box.close()}
}
run().catch(e=>{console.error(e);process.exitCode=1})
