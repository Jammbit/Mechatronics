"use strict";
// All world positions in metres. Pose is rear axle centre, heading CCW from +X.
const {PI, sin,cos,tan,atan,atan2,sqrt,floor,ceil,abs,round,hypot,min,max}=Math;
const TAU=PI*2, DEG=PI/180, clamp=(x,a,b)=>max(a,min(x,b)), lerp=(a,b,t)=>a+(b-a)*t;
const WB=.268, TRACK=.235, TYRE=.054, LIDAR=.188, RANGE=X2.maxMM/1000, YAWSTEP=PI/8, RMIN=.55, STEP=RMIN*YAWSTEP;
const W=90,H=56, N=W*H, home=[1,2.8,0], end=[8,2.8];
const walls=[
 [2.9,0,.3,3.5,.44],[5.2,2.2,.3,3.4,.44],
 [6.9,.7,.5,1,.54],[6.5,3.7,.7,.8,.36]
];
const bounds=[[-.1,-.1,9.2,.1,.30],[-.1,5.6,9.2,.1,.30],[-.1,0,.1,5.6,.30],[9,0,.1,5.6,.30]];
const offset=(p,x,y=0)=>[p[0]+x*cos(p[2])-y*sin(p[2]),p[1]+x*sin(p[2])+y*cos(p[2])];
const distance=(a,b)=>hypot(a[0]-b[0],a[1]-b[1]);
const id=(x,y)=>floor(y*10)*W+floor(x*10);
const approach=(a,b,d)=>a+clamp(b-a,-d,d);
function predict(p,d,dyaw){
 const a=p[2]+dyaw*.5, l=abs(dyaw)<1e-8?d:d*2*sin(dyaw*.5)/dyaw;
 return [p[0]+l*cos(a),p[1]+l*sin(a),p[2]+dyaw];
}
