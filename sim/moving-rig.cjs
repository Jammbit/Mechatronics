'use strict';
// Test-only world. The normal Rig supplies steering play, tyre dynamics,
// braking, encoder ticks, gyro and the 60 Hz / 6 Hz instrument schedule.
const {Rig,rawRange}=require('./rig.cjs');
const {LIDAR,offset,clamp}=require('../car/geometry.js');
const X2=require('../car/x2.js');
const {rayDistance}=require('../car/monitor/demo.js');
const {cos,sin,hypot,min,sqrt}=Math;

// Linear travel between two resting positions. Turn times lie on tick
// boundaries so the sweep test below covers the whole interval.
function mover(start,end,from,to,radius=.20){
 const a=Math.round(start*60),b=Math.round(end*60);
 if(b<=a)throw Error('Empty obstacle motion');
 const dx=to[0]-from[0],dy=to[1]-from[1];
 return {radius,at(t){
  const f=clamp((t*60-a)/(b-a),0,1);
  return [from[0]+f*dx,from[1]+f*dy];
 }};
}

function range(x,y,dx,dy,t,walls,objects,hit){
 let r=rayDistance(x,y,dx,dy,walls);
 let target=null;
 for(const object of objects){
  const [cx,cy]=object.at(t),u=cx-x,v=cy-y;
  const along=u*dx+v*dy,cross=u*dy-v*dx;
  const h=object.radius**2-cross**2;
  if(h>=0&&along>0&&along-sqrt(h)<r){
   r=along-sqrt(h);target=object;
  }
 }
 if(hit)hit.target=target;
 return r;
}

// Minimum distance to the origin along a straight segment.
function nearest(x,y,u,v){
 const dx=u-x,dy=v-y;
 const t=clamp(-(x*dx+y*dy)/(dx*dx+dy*dy||1),0,1);
 return hypot(x+t*dx,y+t*dy);
}

function clearance(before,after,t,walls,objects){
 let fixed=Infinity,moving=Infinity;
 for(const x of [0,.09,.18,.27]){
  const [a,b]=offset(before,x),[c,d]=offset(after,x);
  for(const [x0,y0,x1,y1] of walls){
   fixed=min(fixed,nearest(x0-c,y0-d,x1-c,y1-d)-.15);
  }
  for(const object of objects){
   const [u,v]=object.at(t-1/60),[w,z]=object.at(t);
   // Sweep each body disc relative to the moving obstacle. This also
   // detects impacts between ticks or when the vehicle is at rest.
   moving=min(moving,nearest(a-u,b-v,c-w,d-z)-.15-object.radius);
  }
 }
 return {moving,fixed};
}

class MovingRig extends Rig{
 constructor({walls,objects,...mechanics}){
  super(mechanics);
  this.pose=[0,0,0];this.walls=walls;this.objects=objects;
  this.hits=new Set();
 }
 // Do not clamp motion to the stock simulator's room. The scorer ends
 // the trial on the first contact in this course's launch frame.
 contact(){return false}
 scanPart(before,after,at,n){
  if(!at)this.hits.clear();
  const hit={};
  for(let j=0;j<n;j++){
   const f=(j+.5)/n,i=at+j,yaw=before[2]+(after[2]-before[2])*f;
   const x=before[0]+(after[0]-before[0])*f+LIDAR*cos(yaw);
   const y=before[1]+(after[1]-before[1])*f+LIDAR*sin(yaw);
   const a=yaw+i*X2.step,t=this.frame?this.t-(1-f)/60:0;
   const r=range(x,y,cos(a),sin(a),t,this.walls,this.objects,hit);
   let v=this.scanRng;v^=v<<13;v^=v>>>17;v^=v<<5;this.scanRng=v;
   this.sweep[i]=rawRange(r/cos(X2.tilt),(v>>>0)/2147483648-1,this.biasGain);
   if(hit.target&&this.sweep[i]>=X2.minMM&&this.sweep[i]<X2.maxMM)this.hits.add(hit.target);
  }
 }
}
module.exports={MovingRig,mover,range,clearance};
