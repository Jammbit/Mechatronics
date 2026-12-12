'use strict';
const X2=require('./x2.js');
const {atan2,round,sin,cos,sqrt,abs,hypot}=Math;
const {LIDAR,clamp,offset}=require('./geometry.js');

// Incremental scan matching. All coordinates are relative to a previous measured
// sweep and the controller's own launch-frame pose. No external landmarks.
const beams=X2.count,scanArray=()=>new Float64Array(beams);
const usableRange=mm=>mm>=X2.minMM&&mm<X2.maxMM;
const bearingBin=(x,y)=>(round(atan2(y,x)/X2.step)+beams)%beams;
// Assumed bench calibration for this example unit. The manufacturer's mean
// errors alone cannot determine an individual sensor's signed calibration.
const bench=[[120,120],[140,120],[1020,1000],[1035,1000],[4140,4000],[6210,6000]];
const ranges=(()=>{
 const table=new Float64Array(X2.maxMM+1);
 for(let i=X2.minMM,j=1;i<=X2.maxMM;i++){
  if(i>bench[j][0]&&j<bench.length-1)j++;
  const [a,b]=bench[j-1],[c,d]=bench[j];
  table[i]=(b+(i-a)*(d-b)/(c-a))*cos(X2.tilt)/1000;
 }
 return table;
})();
class ScanTracker{
 constructor(){
  this.reference=null;this.x=scanArray();this.y=scanArray();
  this.nx=scanArray();this.ny=scanArray();this.indices=new Int16Array(beams);
  this.px=scanArray();this.py=scanArray();this.ox=scanArray();this.oy=scanArray();
  this.corrections=0;this.matches=0;this.lastShift=0;this.headingShift=0;
 }
 project(mm,t,history){
  // Express each beam's origin AND endpoint in the scanner frame at t.
  // Relative wheel/gyro motion is available even before the first ICP fix.
  const moving=history&&history.length>1,final=moving?history.at(-1).pose:[0,0,0];
  const c=cos(final[2]),s=sin(final[2]);
  let j=0;
  for(let i=0;i<beams;i++){
   let x=0,y=0,a=0;
   if(moving){
    const time=t-(beams-i-.5)/X2.samplesPerSecond;
    while(j+2<history.length&&history[j+1].time<time)j++;
    const l=history[j],r=history[j+1],f=clamp((time-l.time)/(r.time-l.time),0,1);
    const dx=l.pose[0]+(r.pose[0]-l.pose[0])*f-final[0];
    const dy=l.pose[1]+(r.pose[1]-l.pose[1])*f-final[1];
    a=l.pose[2]+(r.pose[2]-l.pose[2])*f-final[2];
    x=dx*c+dy*s+LIDAR*(cos(a)-1);y=-dx*s+dy*c+LIDAR*sin(a);
   }
   this.ox[i]=x;this.oy[i]=y;
   const d=ranges[mm[i]]||0;
   this.px[i]=x+d*cos(a+i*X2.step);this.py[i]=y+d*sin(a+i*X2.step);
  }
 }
 anchor(mm,pose,t){
  this.reference={origin:offset(pose,LIDAR),yaw:pose[2],t};
  this.x.set(this.px);this.y.set(this.py);this.indices.fill(-1);
  // Fit local surface normals. Skip open space, corners and range jumps.
  this.nx.fill(0);this.ny.fill(0);
  for(let i=1;i<beams-1;i++){
   // The first and last rays are separated by nearly a full revolution in time.
   const l=i-1,r=i+1;
   if(!usableRange(mm[l])||!usableRange(mm[i])||!usableRange(mm[r]))continue;
   const u=this.x[r]-this.x[l],v=this.y[r]-this.y[l],span=sqrt(u*u+v*v);
   if(span<.005||span>.22)continue;
   const nx=-v/span,ny=u/span;
   if(abs((this.x[i]-this.x[l])*nx+(this.y[i]-this.y[l])*ny)>.0025)continue;
   this.nx[i]=nx;this.ny[i]=ny;
   this.indices[bearingBin(this.x[i],this.y[i])]=i;
  }
 }
 update(mm,pose,t,history){
  this.project(mm,t,history);
  this.lastShift=0;this.headingShift=0;this.matches=0;
  const ref=this.reference;
  if(ref&&t-ref.t>0&&t-ref.t<=.32){
   const c=cos(ref.yaw),s=sin(ref.yaw),dx=pose[0]-ref.origin[0],dy=pose[1]-ref.origin[1];
   const tx=dx*c+dy*s,ty=-dx*s+dy*c,angle=pose[2]-ref.yaw;
   if(abs(tx+LIDAR)+abs(ty)+abs(angle)>.0005){
    const shift=this.fit(mm,tx,ty,angle);
    if(shift){
     const [x,y,a]=shift;
     pose=[pose[0]+x*c-y*s,pose[1]+x*s+y*c,pose[2]+a];
     this.lastShift=hypot(x,y);this.headingShift=a;
     if(this.lastShift>.0003||abs(a)>.0003)this.corrections++;
    }
   }
  }
  this.anchor(mm,pose,t);
  return pose;
 }
 fit(mm,tx,ty,angle){
  // Project every other return into the previous scanner frame. Linearize
  // point-to-line residuals about encoder + gyro odometry. Solve for a small
  // translation and rotation about the rear axle, with a strong gyro prior.
  const c=cos(angle),s=sin(angle);
  let xx=0,xy=0,yy=0,xa=0,ya=0,aa=0,bx=0,by=0,ba=0;
  for(let i=0;i<beams;i+=2){
   if(!usableRange(mm[i]))continue;
   const u=LIDAR+this.px[i],v=this.py[i];
   const rx=u*c-v*s,ry=u*s+v*c,x=tx+rx,y=ty+ry;
   const j=this.indices[bearingBin(x,y)];
   if(j<0)continue;
   const nx=this.nx[j],ny=this.ny[j];
   const ex=this.x[j]-x,ey=this.y[j]-y,e=nx*ex+ny*ey;
   if(ex*ex+ey*ey>.0121||abs(e)>.065)continue;
   const w=1/(1+(e/.025)**2),na=rx*ny-ry*nx;
   xx+=w*nx*nx;xy+=w*nx*ny;yy+=w*ny*ny;
   xa+=w*nx*na;ya+=w*ny*na;aa+=w*na*na;
   bx+=w*nx*e;by+=w*ny*e;ba+=w*na*e;
   this.matches++;
  }
  // A single flat wall cannot constrain travel along it. Keep the motion
  // estimate unchanged if coverage is poor or the fit is implausibly large.
  if(this.matches<20||xx+yy<14||xx*yy-xy*xy<.014*(xx+yy)**2)return null;
  xx+=.6;yy+=.6;aa+=50;
  const det=xx*yy-xy*xy;
  const px=(yy*bx-xy*by)/det,py=(xx*by-xy*bx)/det;
  const ux=(yy*xa-xy*ya)/det,uy=(xx*ya-xy*xa)/det;
  const a=(ba-px*xa-py*ya)/(aa-ux*xa-uy*ya),x=px-ux*a,y=py-uy*a;
  if(x*x+y*y>.05*.05||abs(a)>.008)return null;
  return [x,y,a];
 }
}

module.exports={ScanTracker,usableRange,ranges};
