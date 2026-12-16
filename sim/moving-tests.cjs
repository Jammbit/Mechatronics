'use strict';
// Deterministic stress test. The controller sees only its normal sample
// stream and goal. World coordinates and contact scores stay in this file.
const assert=require('node:assert/strict');
const {createCar}=require('../car');
const {distance,RES}=require('../car/geometry.js');
const {course}=require('./demo.js');
const {wallGeometry}=require('../car/monitor/map.js');
const {MovingRig,mover,range,clearance}=require('./moving-rig.cjs');

const room=course.slice(0,4),goal=[5.9,0];
const lane=[...room,[-1,-.75,7,-.75],[-1,.75,7,.75]];
function crossing(x,t,speed,sign,slope=0){
 const span=1.95;
 return mover(t-span/speed,t+span/speed,
  [x-slope*span,sign*span],[x+slope*span,-sign*span]);
}
function* cases(full){
 for(const seed of full?[42,11,9,78,1,3,18,37]:[42]){
  for(const [play,disturbance] of full?[[6,1],[10,1.5]]:[[6,1]]){
   const make=(name,objects,extra={})=>({
    name,seed,play,disturbance,walls:room,goal,objects,...extra
   });
   yield make('empty',[]);
   yield make('diagonals',[],{walls:course,goal:[6.15,.55]});
   yield make('blocked-goal',[mover(3.5,5.5,goal,[5.9,2])]);
   yield make('gate',[mover(4,5,[2.8,0],[2.8,.54])],{walls:lane});
   yield make('overtake',[mover(0,9,[1.45,0],[4.85,0])]);
   for(const side of [-1,1]){
    const direction=side>0?'left':'right';
    const cross=(speed,t=3.5)=>crossing(2.8,t,speed,side);
    for(const speed of full?[.6,1,1.6]:[1]){
     for(const t of full?[3,3.5,4]:[3.5]){
      yield make('cross',[cross(speed,t)],{direction,speed,crossAt:t});
     }
    }
    yield make('oblique',[crossing(2.8,3.5,1,side,-.5)],{direction});
    yield make('occluded',[cross(1.3)],{direction,walls:[...room,[2.4,side*.62,2.4,side*2.5]]});
    yield make('double',[cross(1,2.6),crossing(4.5,6.8,1.2,-side)],{direction});
    yield make('dropout',[cross(1.2)],{direction,outage:[2.25,3.25]});
    yield make('slalom',[mover(3.25,5.75,[2.87,1+side*1.2],[2.87,1-side*1.2],.18)],
     {direction,walls:course,goal:[6.15,.55]});
   }
  }
 }
}

// Validate the scoring independently, including a moving object crossing a
// stationary car between two samples, and a ray hitting a translated circle.
{
 const p=[0,0,0],o=mover(0,1/60,[1,-1],[1,1]);
 assert.equal(range(0,0,1,0,0,room,[o]),7.4);
 assert.equal(range(0,0,1,0,1/120,room,[o]),.8);
 assert.equal(range(0,0,1,0,1/120,[[.5,-1,.5,1]],[o]),.5);
 assert(clearance(p,p,1/60,room,[o]).moving>0);
 const hit=mover(0,1/60,[.25,-1],[.25,1]);
 assert(clearance(p,p,1/60,room,[hit]).moving<0);
 assert(clearance(p,p,1/60,[[.4,-1,.4,1]],[]).fixed<0);
}

function caseId({name,direction,speed,crossAt,seed,play}){
 return [name,direction,speed,crossAt,seed,play].filter(v=>v!==undefined).join('-');
}
function trial(spec,{trace,record}={}){
 const rig=new MovingRig(spec),car=createCar();
 car.operator({action:'goal',goal:spec.goal});
 let closest=Infinity,wall=Infinity,error=0,paused=0,plans=0;
 let status,cmd,timeout=false,previous=0;
 let firstDrive=null,firstSeen=null,firstStopOrReverse=null;
 let longestWait=0,wait=0;
 let outcome='time-limit';
 for(let tick=0;tick<60*30;tick++){
  const {outage}=spec;
  rig.lidarOn=!outage||rig.t<outage[0]||rig.t>=outage[1];
  const sample=rig.sample();
  if(record)record.push(sample);
  cmd=car.sense(sample);
  const frame=car.report();
  status=frame.status;
  assert.notEqual(status,'Sensor fault');
  assert(Number.isFinite(cmd.speed)&&Number.isFinite(cmd.steer));
  if(status==='LiDAR timeout'){
   timeout=true;assert.equal(cmd.speed,0);
  }
  if(sample.rangeMM){
   if(rig.hits.size&&firstSeen===null)firstSeen=rig.t;
   const map=car.snapshot({measured:true});
   const {segments,dots}=wallGeometry({...map,cellSize:RES});
   assert(segments.every(s=>s.slice(0,4).every(Number.isFinite)));
   assert(dots.every(p=>Number.isFinite(p.x)&&Number.isFinite(p.y)));
  }
  error=Math.max(error,distance(frame.est,rig.pose));
  plans=frame.plans;
  if(!cmd.speed&&status!=='Arrived'){
   paused++;longestWait=Math.max(longestWait,++wait);
  }else wait=0;
  if(cmd.speed&&firstDrive===null)firstDrive=rig.t;
  if(previous>0&&cmd.speed<=0&&status!=='Arrived'&&firstStopOrReverse===null)firstStopOrReverse=rig.t;
  if(trace&&(sample.rangeMM||Math.sign(previous)!==Math.sign(cmd.speed))){
   trace({time:rig.t,pose:rig.pose.slice(),speed:rig.speed,cmd,status,plans,
    objects:spec.objects.map(o=>o.at(rig.t)),visibleObjects:sample.rangeMM?rig.hits.size:null});
  }
  previous=cmd.speed;
  const before=rig.pose;
  rig.tick(cmd);
  const {fixed,moving}=clearance(before,rig.pose,rig.t,spec.walls,spec.objects);
  closest=Math.min(closest,moving);wall=Math.min(wall,fixed);
  if(fixed<=0||moving<=0){
   outcome=fixed<=0?'wall-contact':rig.speed===0?'struck-stopped':'moving-contact';
   break;
  }
  if(status==='Arrived'&&rig.speed===0){
   outcome=distance(rig.pose,spec.goal)<.22?'arrived':'off-target';break;
  }
 }
 if(spec.outage&&rig.t>spec.outage[1])assert(timeout);
 const {name,seed,play,disturbance,direction,speed,crossAt}=spec;
 const rounded=v=>Number.isFinite(v)?+v.toFixed(4):null;
 return {id:caseId(spec),name,seed,play,disturbance,direction,speed,crossAt,outcome,status,time:rounded(rig.t),
  movingGap:rounded(closest),wallGap:rounded(wall),poseError:rounded(error),
  actualSpeed:rounded(rig.speed),command:rounded(cmd.speed),plans,
  firstDrive:rounded(firstDrive),firstSeen:rounded(firstSeen),firstStopOrReverse:rounded(firstStopOrReverse),
  pauseSeconds:rounded(paused/60),longestWait:rounded(longestWait/60),timeout};
}

function summary(results){
 const rows=[];
 for(const name of new Set(results.map(r=>r.name))){
  const group=results.filter(r=>r.name===name);
  const count=outcome=>group.filter(r=>r.outcome===outcome).length;
  rows.push({name,runs:group.length,arrived:count('arrived'),moving:count('moving-contact'),
   stopped:count('struck-stopped'),wall:count('wall-contact'),limit:count('time-limit'),
   missed:count('off-target')});
 }
 console.table(rows);
 console.log(results.filter(r=>r.outcome==='arrived').length,'of',results.length,'arrived without contact.');
}

// Replay only recorded sensor samples through a fresh in-memory controller.
// Never pass object coordinates or the simulated collision flag to the map.
async function replay(samples,goal,kiosk){
 const {startMonitor}=require('../car/monitor.js');
 const car=createCar();
 const server=await startMonitor(car,{port:8081,label:'Replay',kiosk});
 console.log('Looping sensor replay at http://127.0.0.1:'+server.address().port);
 let i=0;
 const timer=setInterval(()=>{
  if(i===0){
   car.operator({action:'forget'});
   car.operator({action:'goal',goal});
  }
  if(i<samples.length)car.sense(samples[i]);
  if(++i===samples.length+60)i=0;
 },1000/60);
 server.once('close',()=>clearInterval(timer));
 return server;
}

if(require.main===module){
 const args=process.argv.slice(2);
 const selected=args.find(a=>a.startsWith('--case='))?.slice(7);
 const trace=args.includes('--trace')?row=>console.error(JSON.stringify(row)):null;
 const record=args.includes('--monitor')||args.includes('--kiosk')?[]:null;
 if(record&&!selected)throw Error('Select one replay with --case=ID');
 let replayGoal;
 const results=[];
 for(const spec of cases(selected||args.includes('--sweep'))){
  if(selected&&caseId(spec)!==selected)continue;
  results.push(trial(spec,{trace,record}));
  replayGoal=spec.goal;
 }
 assert(results.length,'Unknown case ID');
 if(args.includes('--json')||selected)console.log(JSON.stringify(results,null,2));
 else summary(results);
 if(results.some(r=>r.outcome!=='arrived'))process.exitCode=1;
 if(record)replay(record,replayGoal,args.includes('--kiosk')).catch(e=>{console.error(e);process.exitCode=1});
}
module.exports={cases,caseId,trial,summary,replay};
