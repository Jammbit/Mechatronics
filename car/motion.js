'use strict';
// Shared by the Pi viewer and the controller. The pose is the rear axle
// centre, in metres, with positive yaw to the left. No clock or I/O here.
const Motion=(()=>{
 const {cos,sin,hypot,abs,floor,min,max,PI}=Math;
 const TRACK=.235,TYRE=.054,LIDAR=.188;
 const metresPerTick=2*PI*TYRE/1024;
 const sensorGap=.25,scanGap=.32;
 function arc(distance,angle){
  const a=angle/2,k=abs(a)<1e-8?distance:distance*sin(a)/a;
  return [k*cos(a),k*sin(a)];
 }
 function move([x,y,a],u,v,turn){
  return [x+u*cos(a)-v*sin(a),y+u*sin(a)+v*cos(a),a+turn];
 }

 // Match ordered returns to nearby line elements of the previous sweep.
 // Only put missing degrees of freedom in the normal equations. With an
 // encoder, the rear wheel arc constrains translation. With a gyro, the
 // rotation stays fixed throughout, including during correspondence search.
 function align(previous,current,angle,wheel,checkStill){
  const turn=angle===null,slide=wheel===null;
  const grid=new Map(),cell=.24;
  const key=(i,j)=>i+j*512;
  // Keep the spacing used to estimate a surface normal as dense scans
  // add more points. Adjacent rays can be only millimetres apart up close.
  const span=max(1,Math.ceil(previous.length/500));
  for(let i=span;i<previous.length-span;i++){
   const [x,y]=previous[i],[l,b]=previous[i-span],[r,t]=previous[i+span];
   const d=hypot(r-l,t-b);
   if(d<.008||d>.45||hypot(l-x,b-y)>.24||hypot(r-x,t-y)>.24)continue;
   const nx=(b-t)/d,ny=(r-l)/d;
   if(abs(nx*(x-l)+ny*(y-b))>.035)continue;
   const k=key(floor(x/cell),floor(y/cell));
   if(!grid.has(k))grid.set(k,[]);
   grid.get(k).push({x,y,nx,ny});
  }
  const stationary=checkStill?new Float64Array(current.length):null;
  const candidate=checkStill?new Float64Array(current.length):null;
  let a=angle??0,u=0,v=0;
  for(let iter=0;iter<10;iter++){
   const c=cos(a),s=sin(a),distance=slide?0:wheel+a*TRACK/2;
   if(!slide)[u,v]=arc(distance,a);
   let xx=0,xy=0,yy=0,xa=0,ya=0,aa=0,bx=0,by=0,ba=0,n=0,error=0;
   const scores=iter===0?stationary:candidate;
   if(checkStill&&iter>1)scores.fill(0);
   for(let index=0;index<current.length;index++){
    const [x,y]=current[index];
    const rx=c*x-s*y,ry=s*x+c*y,px=rx+u,py=ry+v;
    const ix=floor(px/cell),iy=floor(py/cell);
    let near=null,best=(iter<3?cell:.13)**2;
    for(let j=iy-1;j<=iy+1;j++)for(let i=ix-1;i<=ix+1;i++){
     const bucket=grid.get(key(i,j));
     if(!bucket)continue;
     for(const p of bucket){
      const d=(px-p.x)**2+(py-p.y)**2;
      if(d<best){near=p;best=d}
     }
    }
    if(!near)continue;
    const {nx,ny}=near,e=nx*(near.x-px)+ny*(near.y-py);
    // Same neighbourhood for both hypotheses, even in the wider initial
    // search. Only credit matches within 5 cm of the reference surface.
    if(checkStill&&best<.13**2)scores[index]=max(0,.05-abs(e));
    // Reduce the influence of moving objects and occlusion edges.
    const w=min(1,(iter<3?.06:.02)/max(.001,abs(e)));
    if(slide){
     xx+=w*nx*nx;xy+=w*nx*ny;yy+=w*ny*ny;bx+=w*nx*e;by+=w*ny*e;
    }
    if(turn){
     const z=nx*((slide?0:TRACK/2)-ry)+ny*(rx+(slide?0:distance/2));
     aa+=w*z*z;ba+=w*z*e;
     if(slide){xa+=w*nx*z;ya+=w*ny*z}
    }
    n++;error+=min(.1,abs(e));
   }
   if(n<max(18,.38*current.length))return null;
   let du=0,dv=0,da=0;
   if(slide){
    const det=xx*yy-xy*xy;
    if(det<.012*(xx+yy)**2)return null; // parallel surfaces
    du=(yy*bx-xy*by)/det;dv=(xx*by-xy*bx)/det;
    if(turn){
     const x=(yy*xa-xy*ya)/det,y=(xx*ya-xy*xa)/det;
     aa-=xa*x+ya*y;ba-=xa*du+ya*dv;
     if(aa<.004*n)return null;
     da=ba/aa;du-=x*da;dv-=y*da;
    }
   }else{
    if(aa<.004*n)return null;
    da=ba/aa;
   }
   a+=da;u+=du;v+=dv;
   if(abs(a)>.55||hypot(u,v)>.55)return null;
   if(iter===9||abs(da)+hypot(du,dv)<.0002){
    if(error/n>.035)return null;
    if(!slide)[u,v]=arc(wheel+a*TRACK/2,a);
    const still=checkStill&&!supportsMotion(stationary,scores,current);
    return {u,v,a,n,still};
   }
  }
 }

 // In the LiDAR-only viewer, the first pass tests the unchanged pose.
 // Demand a meaningful reduction in scan error, including some improvement
 // away from the centre of the returns that favour movement. A nearby
 // passing object can fill much of the scan without the room moving.
 function supportsMotion(stationary,moved,points){
  const count=points.length;
  let loss=.05*count,gain=0,x=0,y=0,weight=0;
  for(let i=0;i<count;i++){
   loss-=stationary[i];
   const d=moved[i]-stationary[i];
   gain+=d;
   if(d>0){x+=d*points[i][0];y+=d*points[i][1];weight+=d}
  }
  // Require at least 1.5 mm mean improvement and an 18% error reduction.
  if(gain<max(.0015*count,.18*loss))return false;
  x/=weight;y/=weight;
  let outside=0;
  for(let i=0;i<count;i++){
   if((points[i][0]-x)**2+(points[i][1]-y)**2>.5**2)outside+=moved[i]-stationary[i];
  }
  // At least 15% of that gain must be supported beyond a half-metre radius.
  return outside>=max(.001*count,.15*gain);
 }

 class Tracker{
  constructor({holdStill=false,maxPoints=500}={}){
   this.holdStill=holdStill;
   this.maxPoints=maxPoints;
   this.pose=[0,0,0];this.travel=0;this.wheel=0;
   this.encoder=this.gyro=this.ref=null;
   this.speed=this.yaw=null;
   this.distanceAt=this.angleAt=-Infinity;
   this.sources={rotation:null,travel:null};
  }
  // Omission means "no new sample". An explicit null disconnects immediately.
  // Rebase cumulative counts after a gap. Never replay missing revolutions.
  update(sample,cloud){
   const {time,ticks,gyroZ}=sample;
   if(gyroZ===null||(this.gyro&&time-this.gyro.time>sensorGap))this.gyro=null;
   if(ticks===null||(this.encoder&&time-this.encoder.time>sensorGap))this.encoder=null;
   let da=0,ds=0;
   if(Number.isFinite(gyroZ)){
    if(this.gyro)da=gyroZ*(time-this.gyro.time);
    this.gyro={time,gyroZ};this.yaw=gyroZ;
    this.angleAt=-Infinity;
   }
   if(Number.isSafeInteger(ticks)){
    const dt=this.encoder?time-this.encoder.time:0;
    ds=dt>0?(ticks-this.encoder.ticks)*metresPerTick:0;
    // A counter reset is a new baseline, never a jump in the map.
    if(abs(ds)>4*dt+.01)ds=0;
    this.encoder={time,ticks};this.wheel+=ds;
    this.speed=dt>0?(ds+da*TRACK/2)/dt:0;
    this.distanceAt=-Infinity;
   }
   if(this.encoder){
    ds+=da*TRACK/2;
    this.travel+=abs(ds);
    this.pose=move(this.pose,...arc(ds,da),da);
   }else if(da)this.pose=move(this.pose,0,0,da);
   if(cloud)this.scan(time,cloud);
   this.sources=this.sourcesAt(time);
   if(!this.sources.rotation)this.yaw=null;
   if(!this.sources.travel)this.speed=null;
  }
  sourcesAt(time){
   return {
    rotation:this.gyro&&time-this.gyro.time<=sensorGap?'gyro':time-this.angleAt<=scanGap?'lidar':null,
    travel:this.encoder&&time-this.encoder.time<=sensorGap?'encoder':time-this.distanceAt<=scanGap?'lidar':null
   };
  }
  scan(time,cloud){
   // Keep a bounded reference even while both motion sensors are present,
   // so a dropout can resume with the next turn without matching in standby.
   const points=[],step=max(1,Math.ceil(cloud.length/this.maxPoints));
   for(let i=0;i<cloud.length;i+=step)points.push([cloud[i][0]+LIDAR,cloud[i][1]]);
   const ref=this.ref,dt=ref?time-ref.time:0;
   this.angleAt=this.distanceAt=-Infinity;
   if((!this.gyro||!this.encoder)&&dt>0&&dt<=scanGap){
    const angle=this.gyro?this.pose[2]-ref.pose[2]:null;
    const wheel=this.encoder?this.wheel-ref.wheel:null;
    const checkStill=this.holdStill&&!this.gyro&&!this.encoder;
    const fit=align(ref.points,points,angle,wheel,checkStill);
    // A partial view may line up with an unrelated part of the old room.
    // Also require overlap relative to the reference before moving the map.
    if(fit&&(!this.holdStill||fit.n>=.38*ref.points.length)){
     let {u,v,a}=fit;
     // In the USB room viewer, compare small changes to one fixed sweep
     // while parked. Accumulating noise between adjacent sweeps otherwise
     // rotates the map. Real slow motion builds up against the same anchor.
     if(checkStill&&(fit.still||hypot(u,v)<.008&&abs(a)<.005)){
      this.pose=ref.pose;this.travel=ref.travel;
      this.speed=this.yaw=0;
      this.angleAt=this.distanceAt=time;
      this.ref={...ref,time};
      return;
     }
     // Taking the absolute length of every tiny scan jitter would count
     // distance even at rest. Apply the noise floor only to LiDAR estimates.
     if(!this.encoder&&hypot(u,v)<.001)u=v=0;
     if(!this.gyro&&abs(a)<.00035){
      a=0;
      if(this.encoder)[u,v]=[wheel,0];
     }
     this.pose=move(ref.pose,u,v,a);
     if(!this.gyro){this.angleAt=time;this.yaw=a/dt}
     if(!this.encoder){
      const distance=hypot(u,v);
      this.speed=(u*cos(a/2)+v*sin(a/2))/dt;
      this.travel=ref.travel+distance;
      this.distanceAt=time;
     }else{
      const ds=wheel+a*TRACK/2;
      this.travel=ref.travel+abs(ds);
      this.speed=ds/dt;
     }
    }
   }
   this.ref={time,points,pose:this.pose,travel:this.travel,wheel:this.wheel};
  }
  get ready(){return !!(this.sources.rotation&&this.sources.travel)}
 }
 return {Tracker,TRACK,TYRE,LIDAR};
})();
if(typeof module!=='undefined')module.exports=Motion;
