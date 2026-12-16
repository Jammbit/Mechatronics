'use strict';
// Both the HTTP monitor and the offline demo show the same sensor data.
const X2=require('../x2.js');
const {ranges}=require('../fusion.js');
const {RES}=require('../geometry.js');

function createFeed(car,demo){
 let camera=null,sequence=0,scan=null,motion=null;
 const close=car.onSample(sample=>{
  if(!sample){motion=scan=camera=null;return}
  const {time,ticks,gyroZ,rangeMM,rgba}=sample;
  motion={time,ticks,gyroZ};
  if(rangeMM)scan={time,mm:Array.from(rangeMM)};
  if(rgba){
   camera={time,at:performance.now(),bytes:new Uint8Array(rgba)};
   sequence++;
  }
 });
 const fresh=()=>camera&&performance.now()-camera.at<500;
 function telemetry(){
  const frame=car.snapshot({measured:true});
  const saturation=ranges[X2.maxMM];
  frame.cloud=frame.cloud.filter(p=>p[2]<saturation);
  if(frame.front>=saturation)frame.front=null;
  return {...frame,demo,cellSize:RES,cameraId:fresh()?sequence:null};
 }
 return {close,telemetry,
  sensors:()=>({motion,scan,cameraTime:fresh()?camera.time:null}),
  pixels:()=>fresh()?camera.bytes:null};
}

module.exports={createFeed};
