'use strict';
// Bench preview only. Generate encoder, gyro and X2 samples for an in-memory
// controller. The display still gets all of its geometry from that controller.
const {createCar,X2}=require('../car/index.js');
const {WB,TRACK,TYRE,LIDAR,TAU,offset,predict}=require('../car/geometry.js');
const {ranges}=require('../car/fusion.js');

// Finite wall segments [x0,y0,x1,y1] in metres, in either endpoint order.
function box(x,y,w,h){
 return [[x,y,x+w,y],[x,y+h,x+w,y+h],[x,y,x,y+h],[x+w,y,x+w,y+h]];
}
const course=[
 ...box(-1.2,-2.5,8.6,5),
 [1.1,-1.2,2.6,.3],[3.15,1.8,5,-.05],
 ...box(5.4,-1.85,1.2,.65),...box(-.6,1.35,1.4,.5)
];

// Solve origin + distance * unitRay = start + u * (end - start).
function rayDistance(x,y,dx,dy,walls){
 let nearest=Infinity;
 for(const [x0,y0,x1,y1] of walls){
  const sx=x1-x0,sy=y1-y0,qx=x0-x,qy=y0-y;
  const cross=dx*sy-dy*sx;
  if(Math.abs(cross)<1e-12){
   // A ray running along a wall can still hit its near endpoint.
   if(Math.abs(qx*dy-qy*dx)<1e-12){
    const start=qx*dx+qy*dy,end=start+sx*dx+sy*dy;
    if(start>0&&start<nearest)nearest=start;
    if(end>0&&end<nearest)nearest=end;
   }
   continue;
  }
  const u=(qx*dy-qy*dx)/cross;
  if(u < -1e-10||u>1+1e-10)continue;
  const distance=(qx*sy-qy*sx)/cross;
  if(distance>0&&distance<nearest)nearest=distance;
 }
 return nearest;
}

const framesPerSweep=60/X2.hz;
function sweep(history,walls){
 const mm=new Uint16Array(X2.count);
 for(let i=0;i<mm.length;i++){
  // Match the controller's rolling scan timing, including turns mid-sweep.
  const t=(i+.5)*framesPerSweep/mm.length,j=Math.floor(t);
  const pose=history[j].map((v,k)=>v+(history[j+1][k]-v)*(t-j));
  const [x,y]=offset(pose,LIDAR);
  const a=pose[2]+i*X2.step,dx=Math.cos(a),dy=Math.sin(a);
  const distance=rayDistance(x,y,dx,dy,walls);
  // Invert the controller's example calibration.
  let lo=X2.minMM,hi=X2.maxMM;
  while(lo<hi){
   const mid=(lo+hi)>>1;
   if(ranges[mid]<distance)lo=mid+1;else hi=mid;
  }
  mm[i]=lo;
 }
 return mm;
}

function createDemo({walls=course,goal=[6.15,.55]}={}){
 const car=createCar();
 let pose,ticks,gyroZ,frame,arrived,history;
 function restart(){
  car.operator({action:'forget'});
  car.operator({action:'goal',goal});
  pose=[0,0,0];ticks=gyroZ=frame=arrived=0;
  history=Array(framesPerSweep).fill(pose);
 }
 restart();
 function step(){
  if(arrived>=120||frame>=60*25)restart();
  const sample={time:frame/60,ticks:Math.round(ticks),gyroZ};
  history.push(pose);
  if(frame%framesPerSweep===0){
   sample.rangeMM=sweep(history,walls);
   history=[pose];
  }
  const {speed,steer}=car.sense(sample);
  gyroZ=speed*Math.tan(steer)/WB;
  pose=predict(pose,speed/60,gyroZ/60);
  ticks+=(speed-gyroZ*TRACK/2)/60*1024/(TAU*TYRE);
  if(!speed&&car.report().status==='Arrived')arrived++;
  frame++;
 }
 return {car,step,get pose(){return pose.slice()}};
}
module.exports={createDemo,rayDistance,course};
