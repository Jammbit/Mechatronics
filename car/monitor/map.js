'use strict';
// The car map uses the rear axle's launch frame.
// The display has no access to scene geometry or true vehicle position.
const {abs,ceil,cos,hypot,max,min,round,sin,PI}=Math;
const TAU=2*PI,DEG=PI/180;
const clamp=(v,a,b)=>max(a,min(b,v));

function surface(canvas){
 const w=canvas.clientWidth,h=canvas.clientHeight;
 const ratio=min(2,Math.sqrt(2400000/max(1,w*h)));
 const width=round(w*ratio),height=round(h*ratio);
 if(canvas.width!==width)canvas.width=width;
 if(canvas.height!==height)canvas.height=height;
 const q=canvas.getContext('2d');
 q.setTransform(ratio,0,0,ratio,0,0);
 q.fillStyle='#0c151d';q.fillRect(0,0,w,h);
 return {q,w,h};
}

// Fit a line through measured cell positions in any orientation. Use the
// whole run to find its direction so noisy endpoints cannot tilt a long wall.
function measuredLine(chain,lo,hi,tolerance){
 let x=0,y=0,xx=0,yy=0,xy=0;
 for(let i=lo;i<=hi;i++){x+=chain[i].x;y+=chain[i].y}
 x/=hi-lo+1;y/=hi-lo+1;
 for(let i=lo;i<=hi;i++){
  const u=chain[i].x-x,v=chain[i].y-y;
  xx+=u*u;yy+=v*v;xy+=u*v;
 }
 const angle=Math.atan2(2*xy,xx-yy)/2,c=cos(angle),s=sin(angle);
 let first=Infinity,last=-Infinity;
 for(let i=lo;i<=hi;i++){
  const u=chain[i].x-x,v=chain[i].y-y;
  if(abs(c*v-s*u)>tolerance)return null;
  const t=c*u+s*v;
  first=min(first,t);last=max(last,t);
 }
 return [x+first*c,y+first*s,x+last*c,y+last*s,chain[lo].saved];
}

// Follow adjacent observations in both directions, then split each chain at
// corners. A run can change colour without changing its fitted direction.
function wallGeometry({learned,recent,points=[],cellSize,local}){
 const remaining=new Map(),segments=[],dots=[];
 const key=(x,y)=>x+','+y;
 const narrow=new Set(points.map(([x,y])=>key(x,y)));
 function insert([x,y],saved){
  const i=round(x/cellSize),j=round(y/cellSize);
  // Older observations loaded from disk only have the centre of the
  // occupied cell. Their true position may be up to half a diagonal away.
  const coarse=!local&&abs(x-i*cellSize)+abs(y-j*cellSize)<1e-8;
  const tolerance=cellSize*(coarse?Math.SQRT1_2:.11);
  remaining.set(key(i,j),{x,y,i,j,saved,tolerance,narrow:narrow.has(key(x,y))});
 }
 // USB memory refreshes insertion order on each sweep. Start from the same
 // end of each surface and keep provisional hits out of confirmed walls.
 const ordered=list=>local?list.slice().sort(([x,y],[u,v])=>x-u||y-v):list;
 for(const p of ordered(learned))insert(p,true);
 for(const p of ordered(recent))insert(p,false);

 function extend(p){
  const chain=[];
  for(;;){
   let next,nearest=1.8*cellSize;
   for(let i=p.i-1;i<=p.i+1;i++)for(let j=p.j-1;j<=p.j+1;j++){
    const n=remaining.get(key(i,j));
    if(!n||(n.narrow&&p.narrow)||(local&&p.saved!==n.saved))continue;
    const d=hypot(n.x-p.x,n.y-p.y);
    if(d<nearest){nearest=d;next=n}
   }
   if(!next)return chain;
   remaining.delete(key(next.i,next.j));
   chain.push(next);p=next;
  }
 }
 function fit(chain,lo,hi){
  if(local){
   // Two nearby returns could be the ends of different surfaces. Require
   // a third observation before drawing a wall between them.
   if(hi===lo+1){dots.push(chain[lo],chain[hi]);return}
   const line=measuredLine(chain,lo,hi,.35*cellSize);
   if(line){segments.push(line);return}
  }
  const a=chain[lo],b=chain[hi],dx=b.x-a.x,dy=b.y-a.y;
  const length2=dx*dx+dy*dy;
  const project=p=>clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/length2,0,1);
  let split=-1,worst=0;
  for(let i=lo+1;i<hi;i++){
   const p=chain[i],t=project(p);
   const tolerance=p.tolerance+(1-t)*a.tolerance+t*b.tolerance;
   const error=hypot(p.x-a.x-t*dx,p.y-a.y-t*dy)-tolerance;
   if(error>worst){worst=error;split=i}
  }
  if(split!==-1){
   fit(chain,lo,split);fit(chain,split,hi);
   return;
  }
  let x=a.x,y=a.y;
  for(let i=lo+1;i<=hi;i++){
   if(chain[i-1].saved===chain[i].saved)continue;
   const t=(project(chain[i-1])+project(chain[i]))/2;
   segments.push([x,y,a.x+t*dx,a.y+t*dy,chain[i-1].saved]);
   x=a.x+t*dx;y=a.y+t*dy;
  }
  segments.push([x,y,b.x,b.y,b.saved]);
 }
 for(const [id,p] of remaining){
  remaining.delete(id);
  const chain=[...extend(p).reverse(),p,...extend(p)];
  if(chain.length===1)dots.push(p);
  else fit(chain,0,chain.length-1);
 }
 return {segments,dots};
}

function paintMap(canvas,r,options){
 const {q,w,h}=surface(canvas);
 const {est,learned,recent,points,path,trail,goal,cloud,origin,cellSize}=r;
 const top=clamp(h*.135,42,82),bottom=top*.76;
 const available=max(1,h-top-bottom);
 let [cx,cy]=est,k=available*options.zoom/4;
 if(!options.follow){
  let x0=cx,x1=cx,y0=cy,y1=cy;
  function include([x,y]){
   x0=min(x0,x);x1=max(x1,x);y0=min(y0,y);y1=max(y1,y);
  }
  for(const layer of [learned,recent,trail,path,cloud])layer.forEach(include);
  if(goal)include(goal);
  cx=(x0+x1)/2;cy=(y0+y1)/2;
  k=min((w-30)/max(4,x1-x0+.65),available/max(3,y1-y0+.65));
 }
 k=max(2,k);
 const middle=(h+top-bottom)/2,step=k<15?5:k<38?2:k>180?.5:1;
 q.save();
 q.translate(w/2-cx*k,middle+cy*k);q.scale(k,-k);
 q.strokeStyle='#24333e';q.lineWidth=1/k;q.beginPath();
 const dx=w/(2*k),dy=h/k;
 for(let i=0;i<=2*dx/step;i++){
  const x=(ceil((cx-dx)/step)+i)*step;q.moveTo(x,cy-dy);q.lineTo(x,cy+dy);
 }
 for(let i=0;i<=2*dy/step;i++){
  const y=(ceil((cy-dy)/step)+i)*step;q.moveTo(cx-dx,y);q.lineTo(cx+dx,y);
 }
 q.stroke();
 const {segments,dots}=wallGeometry(r);
 const width=(r.local?clamp(.04*k,2.5,6):clamp(cellSize*k*.85,2.5,10))/k;
 q.lineCap='round';q.lineJoin='round';q.lineWidth=width;
 for(const saved of [false,true]){
  q.fillStyle=q.strokeStyle=saved?'#48b5ac':'#f4b965';
  q.beginPath();
  for(const [x,y,u,v,keep] of segments){
   if(keep!==saved)continue;
   q.moveTo(x,y);q.lineTo(u,v);
  }
  q.stroke();
  for(const p of dots)if(p.saved===saved){
   q.beginPath();q.arc(p.x,p.y,width/2,0,TAU);q.fill();
  }
 }
 if(options.laser&&cloud.length){
  q.strokeStyle='#39c5ad55';q.lineWidth=.9/k;q.beginPath();
  cloud.forEach(([x,y],i)=>{
   if(i%10===0){q.moveTo(...origin);q.lineTo(x,y)}
  });
  q.stroke();q.fillStyle='#90f8e8';q.beginPath();
  const hit=clamp(.018*k,.9,1.8)/k;
  for(const [x,y] of cloud){q.moveTo(x+hit,y);q.arc(x,y,hit,0,TAU)}
  q.fill();
 }
 q.strokeStyle='#ffe7a9';q.lineWidth=1.5/k;
 for(const [x,y] of points){
  q.beginPath();q.arc(x,y,max(.095,4/k),0,TAU);q.stroke();
 }
 if(options.trail){
  q.strokeStyle='#719de4';q.lineWidth=clamp(.045*k,2.1,5)/k;q.beginPath();
  for(const [x,y] of trail)q.lineTo(x,y);
  q.lineTo(est[0],est[1]);q.stroke();
 }
 if(options.route){
  const dash=clamp(.16*k,6,18)/k;
  q.strokeStyle='#55e1cc';q.setLineDash([dash,dash*.65]);q.lineWidth=clamp(.05*k,2.5,6)/k;
  q.beginPath();q.moveTo(est[0],est[1]);
  for(const [x,y] of path)q.lineTo(x,y);
  q.stroke();q.setLineDash([]);
 }
 if(goal){
  const radius=clamp(k*.18,8,19)/k;
  q.strokeStyle='#ff7f44';q.lineWidth=radius*.26;
  q.beginPath();q.arc(...goal,radius,0,TAU);q.stroke();
  q.fillStyle='#ff7f44';q.beginPath();q.arc(...goal,radius*.4,0,TAU);q.fill();
 }
 q.translate(est[0],est[1]);q.rotate(est[2]);
 const marker=clamp(k,40,105)/k;
 q.scale(marker,marker);q.fillStyle='#fff';q.strokeStyle='#101c23';q.lineWidth=.035;
 q.beginPath();q.moveTo(.42,0);q.lineTo(-.12,.18);q.lineTo(-.045,0);q.lineTo(-.12,-.18);
 q.closePath();q.fill();q.stroke();q.restore();

 const length=step*k,y=h-bottom*.45;
 q.strokeStyle=q.fillStyle='#b8cbd9';q.lineWidth=1.5;
 q.beginPath();q.moveTo(15,y-5);q.lineTo(15,y);q.lineTo(15+length,y);q.lineTo(15+length,y-5);q.stroke();
 q.font=clamp(w/55,11,17)+'px sans-serif';q.fillText(step+' m',22+length,y+2);
}

// Local scan, forward up. Re-project the controller's deskewed returns around
// the scanner origin. One ring per metre, with no synthetic obstacles.
function paintSweep(canvas,r,fit=false){
 const {q,w,h}=surface(canvas);
 let radius=3.25;
 if(fit)for(const [u,v] of r.cloud)radius=max(radius,hypot(u-r.origin[0],v-r.origin[1])+.1);
 const k=min(w,h)/(2*radius),x=w/2,y=h/2;
 if(k<=0)return;
 q.strokeStyle='#294451';q.lineWidth=1;
 for(let i=1;i*k<hypot(w,h)/2;i++){
  q.beginPath();q.arc(x,y,i*k,0,TAU);q.stroke();
 }
 q.beginPath();q.moveTo(x,0);q.lineTo(x,h);q.moveTo(0,y);q.lineTo(w,y);q.stroke();
 const c=cos(r.est[2]),s=sin(r.est[2]),dot=clamp(k*.08,2,5);
 q.strokeStyle='#3bdac840';q.beginPath();
 r.cloud.forEach(([a,b],i)=>{
  if(i%10)return;
  const dx=a-r.origin[0],dy=b-r.origin[1];
  q.moveTo(x,y);q.lineTo(x+k*(s*dx-c*dy),y-k*(c*dx+s*dy));
 });
 q.stroke();q.fillStyle='#77e8d7';q.beginPath();
 for(const [a,b] of r.cloud){
  const dx=a-r.origin[0],dy=b-r.origin[1],u=x+k*(s*dx-c*dy),v=y-k*(c*dx+s*dy);
  q.moveTo(u+dot/2,v);q.arc(u,v,dot/2,0,TAU);
 }
 q.fill();
 q.fillStyle='#fff';q.beginPath();q.moveTo(x,y-8);q.lineTo(x-5,y+5);q.lineTo(x,y+3);q.lineTo(x+5,y+5);q.fill();
}
if(typeof module!=='undefined')module.exports={wallGeometry};
