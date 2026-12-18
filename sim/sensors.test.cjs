'use strict';
const assert=require('node:assert/strict');
const {createCar}=require('../car');
const {Tracker,TYRE}=require('../car/motion.js');
const {scannerFeed}=require('../car/monitor/serial.js');
const {Rig}=require('./rig.cjs');

// Score the same rolling sweeps in four configurations. The tracker sees
// only the available instruments. The test harness owns the reference pose.
for(const encoder of [false,true])for(const gyro of [false,true]){
 const r=new Rig({disturbance:0,play:0}),car=createCar();
 const expected={rotation:gyro?'gyro':'lidar',travel:encoder?'encoder':'lidar'};
 for(let i=0;i<=300;i++){
  const s=r.sample();
  if(!encoder)delete s.ticks;
  if(!gyro)delete s.gyroZ;
  if(s.rangeMM||encoder||gyro)car.sense(s);
  if(i>=10&&s.rangeMM)assert.deepEqual(car.report().sources,expected);
  if(i<300)r.tick({speed:.30,steer:.20});
 }
 const {est,travel,v}=car.snapshot();
 const metres=Math.hypot(est[0]+1-r.pose[0],est[1]+2.8-r.pose[1]);
 const degrees=Math.abs(est[2]-r.pose[2])*180/Math.PI;
 assert(metres<.07&&degrees<2&&travel>1.3&&v>.20);
 console.log(expected,'final error',metres.toFixed(3),'m',degrees.toFixed(2),'deg');
}

// A minute of stationary range jitter must not accumulate as wheel travel.
{
 const car=createCar(),r=new Rig();
 for(let i=0;i<=3600;i++){
  const {time,rangeMM}=r.sample();
  if(rangeMM)car.sense({time,rangeMM});
  r.tick({speed:0,steer:0});
 }
 const {travel,est}=car.snapshot();
 assert(travel<.01&&Math.abs(est[2])<.01);
}

// No motion heartbeat is needed at the standard 6 Hz scan rate.
{
 const car=createCar(),r=new Rig();
 car.operator({action:'goal',goal:[1,.2]});
 let cmd;
 for(let i=0;i<600;i++){
  const {time,rangeMM}=r.sample();
  if(rangeMM)cmd=car.sense({time,rangeMM});
  if(!i)assert.equal(cmd.speed,0);
  r.tick(cmd);
  if(car.report().status==='Arrived'&&r.speed===0)break;
 }
 assert.equal(car.report().status,'Arrived');
 assert.equal(r.contacts,0);
 assert(Math.hypot(r.pose[0]-2,r.pose[1]-3)<.2);
}

// A changing view must not turn the heading if a real gyro reports zero.
// Hardware is asynchronous and may disconnect explicitly or time out.
function room(angle=0){
 return Array.from({length:360},(_,i)=>{
  const a=i*Math.PI/180-angle;
  return [i,Math.min(2000/Math.abs(Math.cos(a)),1400/Math.abs(Math.sin(a)))];
 });
}
for(const model of ['X4PRO','X2','A1M8']){
 const f=scannerFeed(model);
 const state=t=>f.telemetry(t);
 f.receive(room(),0);
 assert.deepEqual(state(0).sources,{rotation:null,travel:null});
 f.receive(room(.04),.16);
 assert.deepEqual(state(.16).sources,{rotation:'lidar',travel:'lidar'});
 assert(Math.abs(state(.16).est[2]-.04)<.003);
 const before=state(.16).est[2];
 f.motion({gyroZ:0},.17);
 f.receive(room(.06),.32);
 assert.deepEqual(state(.32).sources,{rotation:'gyro',travel:'lidar'});
 assert.equal(state(.32).est[2],before);
 const travelled=state(.32).travel;
 f.motion({ticks:50000,gyroZ:0},.33);
 f.motion({ticks:50128,gyroZ:0},.43);
 f.receive(room(.18),.48);
 assert.deepEqual(state(.48).sources,{rotation:'gyro',travel:'encoder'});
 assert.equal(state(.48).est[2],before);
 assert(Math.abs(state(.48).travel-travelled-Math.PI*TYRE/4)<1e-8);
 f.motion({gyroZ:null,ticks:50128},.50);
 f.receive(room(.21),.64);
 assert.deepEqual(state(.64).sources,{rotation:'lidar',travel:'encoder'});
 assert(state(.64).est[2]>before+.02);
 f.receive(room(.23),.80);
 assert.deepEqual(state(.80).sources,{rotation:'lidar',travel:'lidar'});
 const resumed=state(.80).travel;
 f.motion({ticks:-90000,gyroZ:0},.82);
 assert.equal(state(.82).travel,resumed);
 assert.deepEqual(state(1.3).sources,{rotation:null,travel:null});
 assert.deepEqual(state(1.3).cloud,[]);
 f.receive(room(.4),1.4);
 assert.deepEqual(state(1.4).sources,{rotation:null,travel:null});
 assert.equal(state(1.4).travel,resumed);
}

{
 const m=new Tracker();
 const wall=Array.from({length:120},(_,i)=>[1,i*.02-1]);
 m.update({time:0},wall);
 m.update({time:.15},wall);
 assert(!m.ready);
 m.update({time:.30,gyroZ:0},wall);
 assert.deepEqual(m.sources,{rotation:'gyro',travel:null});
 m.update({time:.40,ticks:52},[]);
 assert(m.ready);
 m.update({time:.50,ticks:52,gyroZ:null},[]);
 assert.deepEqual(m.sources,{rotation:null,travel:'encoder'});
 assert.equal(m.speed,0);
}
console.log('Scan-only goal, all USB models, sensor handoffs, weak geometry and reconnects passed.');
