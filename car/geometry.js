"use strict";
// Isolated controller. No scene, room dimensions, starting coordinates or object types.
// Calibration data describe the car and its instruments, in SI units.
const X2=require('./x2.js');
const {PI,sin,cos,floor,abs,round,hypot,min,max}=Math;
const {TRACK,TYRE,LIDAR}=require('./motion.js');
const WB=.268,TAU=2*PI,DEG=PI/180;
const RMIN=.62,YAWSTEP=PI/8,STEP=RMIN*YAWSTEP,RANGE=X2.maxMM/1000;
const clamp=(x,a,b)=>min(b,max(x,a)),distance=(a,b)=>hypot(a[0]-b[0],a[1]-b[1]);
const offset=(p,x,y=0)=>[p[0]+cos(p[2])*x-sin(p[2])*y,p[1]+sin(p[2])*x+cos(p[2])*y];
function predict(p,d,dyaw){
 const a=p[2]+dyaw*.5, l=abs(dyaw)<1e-8?d:d*2*sin(dyaw*.5)/dyaw;
 return [p[0]+l*cos(a),p[1]+l*sin(a),p[2]+dyaw];
}
// Local storage window: 32 m across, centred on the launch point. Unknown space is unmarked.
const SIDE=320,MID=SIDE/2,RES=.10;
const key=(x,y)=>(round(x/RES)+MID)+(round(y/RES)+MID)*SIDE;
const xy=k=>[(k%SIDE-MID)*RES,(floor(k/SIDE)-MID)*RES];
function valid(p,g){
 if(abs(p[0])>=15||abs(p[1])>=15||g[key(p[0],p[1])])return false;
 if(!g.tight||p.length<3)return true;
 // In a narrow gap test the entire oriented chassis, not just the axle.
 const u=WB*.5*cos(p[2]),v=WB*.5*sin(p[2]);
 return !g[key(p[0]+u,p[1]+v)]&&!g[key(p[0]+2*u,p[1]+2*v)];
}
const stateKey=p=>16*key(p[0],p[1])+((round(p[2]/YAWSTEP)%16+16)%16);
const ARRIVAL_RADIUS=.15;
module.exports={WB,TRACK,TYRE,LIDAR,TAU,DEG,RMIN,YAWSTEP,STEP,RANGE,
 clamp,distance,offset,predict,SIDE,RES,key,xy,valid,stateKey,ARRIVAL_RADIUS};
