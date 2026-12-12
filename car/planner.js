'use strict';
const {abs,round,min,max}=Math;
const {SIDE,RES,key,distance,STEP,valid,stateKey,ARRIVAL_RADIUS,predict,YAWSTEP}=require('./geometry.js');

class Heap {
 constructor(){this.a=[]}
 add(v){const a=this.a;let i=a.length;a.push(v);
  while(i){let j=(i-1)>>1;if(a[j].f<=v.f)break;a[i]=a[j];i=j}a[i]=v}
 take(){const a=this.a,out=a[0],e=a.pop();if(!a.length)return out;
  let i=0,j=1;while(j<a.length){if(j+1<a.length&&a[j+1].f<a[j].f)j++;
   if(e.f<=a[j].f)break;a[i]=a[j];i=j;j=2*i+1}a[i]=e;return out}
}
// Use the car's occupancy grid to estimate how far it is around obstacles.
// The goal seeds a reverse Dijkstra search. Integer costs of 10 and 14 for
// axial and diagonal moves allow 15 rotating buckets instead of a second heap.
const UNKNOWN=0xffffffff;
const neighbours=[1,-1,SIDE,-SIDE,SIDE+1,SIDE-1,1-SIDE,-1-SIDE];
function* distances(start,goal,grid){
 const root=key(goal[0],goal[1]),originKey=key(start[0],start[1]);
 const costs=new Uint32Array(grid.length).fill(UNKNOWN);
 const buckets=Array.from({length:15},()=>[]);
 costs[root]=0;buckets[0].push(root);
 let pending=1,limit=Infinity,steps=0;
 for(let d=0;pending&&d<=limit;d++){
  const bucket=buckets[d%15];
  while(bucket.length){
   if(++steps%8192===0)yield;
   const k=bucket.pop();pending--;
   if(d!==costs[k])continue;
   // Leave room behind the car for a turn or a reversing manoeuvre.
   if(k===originKey)limit=d+200;
   if(k<SIDE||k>=SIDE*(SIDE-1)||k%SIDE===0||k%SIDE===SIDE-1)continue;
   for(let j=0;j<8;j++){
    const m=k+neighbours[j],v=d+(j<4?10:14);
    if(!grid[m]&&v<costs[m]){
     costs[m]=v;buckets[v%15].push(m);pending++;
    }
   }
  }
 }
 return costs;
}

// This field only ranks candidates. Every driving arc still needs full
// clearance, including the intermediate points between grid cells.
function remaining(p,goal,costs){
 const d=costs[key(p[0],p[1])];
 if(d===UNKNOWN)return distance(p,goal)+2;
 const dx=abs(round(p[0]/RES)-round(goal[0]/RES)),dy=abs(round(p[1]/RES)-round(goal[1]/RES));
 const detour=max(0,d-10*max(dx,dy)-4*min(dx,dy));
 // Give a known detour extra weight so the search favours a passable opening.
 return distance(p,goal)+1.2*detour*RES/10;
}

// Keep the original Hybrid A* work limit. A generator lets the controller
// keep receiving samples and respond to a new goal during a long search.
const PLAN_LIMIT=17000,PLAN_SLICE=240;
function* plan(start,goal,grid,arc=STEP){
 if(!valid(goal,grid))return {error:'Goal blocked'};
 if(!valid(start,grid))return {error:'Low clearance'};
 const costs=yield* distances(start,goal,grid);
 if(costs[key(start[0],start[1])]===UNKNOWN)return {error:'No clear route'};
 const open=new Heap(),best=new Map();
 open.add({p:start,g:0,f:0,d:1,parent:null});best.set(stateKey(start),0);
 for(let i=0;open.a.length&&i<PLAN_LIMIT;i++){
  if(i&&i%PLAN_SLICE===0)yield;
  const n=open.take();
  if(n.g>best.get(stateKey(n.p)))continue;
  if(distance(n.p,goal)<ARRIVAL_RADIUS){
   const out=[];for(let t=n;t.parent;t=t.parent)out.push({from:t.parent.p,to:t.p,turn:t.turn,d:t.d});
   return {segments:out.reverse()};
  }
  for(let d of [1,-1])for(let turn of [0,1,-1]){
   const q=predict(n.p,arc*d,YAWSTEP*turn*d);
   if(!valid(q,grid))continue;
   const k=stateKey(q);
   // Prefer another cell of free space for tracking error at a bend.
   const cell=key(q[0],q[1]);
   const close=grid[cell-1]||grid[cell+1]||grid[cell-SIDE]||grid[cell+SIDE];
   const g=n.g+(close ? (arc>STEP ? .22 : .12) : 0)+arc*(d>0?1:1.75)+abs(turn)*.015+(n.d!==d?.75:0)+(n.turn!=null&&n.turn!==turn?.02:0);
   if(g>=(best.get(k)??Infinity)-1e-7)continue;
   let ok=true;
   for(let i=1;i<6;i++)if(!valid(predict(n.p,arc*d*i/6,YAWSTEP*turn*d*i/6),grid)){ok=false;break}
   if(!ok)continue;
   best.set(k,g);
   open.add({p:q,g,f:g+1.32*remaining(q,goal,costs),parent:n,turn,d});
  }
 }
 return {error:open.a.length?'Search limit':'No clear route'};
}

module.exports={plan};
