'use strict';
// The USB viewer accepts arbitrary bearings, ranges and sample counts.
// Store measured positions in the launch frame, not rounded grid centres.
const ScanMemory=(()=>{
 const resolution=.1,limit=12000;
 const key=(x,y)=>Math.round(x/resolution)+Math.round(y/resolution)*1000000;
 const valid=(point,n)=>Array.isArray(point)&&point.length===n&&
  point.every(v=>Number.isFinite(v)&&Math.abs(v)<10000);

 class Memory{
  constructor(saved=[]){
   this.cells=new Map();
   this.learned=[];this.recent=[];this.cleared=0;
   this.turn=0;this.last=-Infinity;
   if(!Array.isArray(saved)||saved.length>limit)throw Error('Invalid map size');
   for(const point of saved){
    if(!valid(point,2))throw Error('Invalid map position');
    this.cells.set(key(...point),{point:point.slice(),keep:true,miss:0});
   }
   this.learned=Array.from(this.cells.values(),c=>c.point);
  }

  observe(time,origin,cloud,tracked){
   const cells=this.cells;
   // Multiple neighbouring beams are one observation, even at close range.
   const hits=new Map();
   for(const [x,y] of cloud){
    const id=key(x,y),p=hits.get(id);
    if(p){p[0]+=x;p[1]+=y;p[2]++}
    else hits.set(id,[x,y,1]);
   }
   this.recent=[];
   const continuous=tracked&&time>this.last&&time-this.last<=.32;
   this.last=tracked?time:-Infinity;
   this.turn++;
   for(const [id,[sx,sy,count]] of hits){
    const x=sx/count,y=sy/count;
    let cell=cells.get(id);
    if(!tracked){
     if(!cell?.keep)this.recent.push([x,y]);
     continue;
    }
    if(!cell||(!cell.keep&&(!continuous||time-cell.last>.6))){
     cell={point:[x,y],start:time,first:origin,turn:this.turn,seen:0,keep:false};
    }
    // Refresh insertion order for bounded eviction during a long session.
    cells.delete(id);cells.set(id,cell);
    cell.last=time;cell.miss=0;
    if(!cell.keep)cell.seen++;
    const weight=cell.keep ? .1 : 1/cell.seen;
    const p=cell.point;
    cell.point=[p[0]+weight*(x-p[0]),p[1]+weight*(y-p[1])];
    if(!cell.keep){
     const age=time-cell.start;
     const moved=Math.hypot(origin[0]-cell.first[0],origin[1]-cell.first[1])>=.38;
     const repeated=cell.seen>=.55*(this.turn-cell.turn+1);
     cell.keep=repeated&&((moved&&age>=1.2&&cell.seen>=7)||(age>=2&&cell.seen>=10));
     if(!cell.keep)this.recent.push(cell.point);
    }
   }
   if(!tracked)return;

   // Occlusion and absent returns say nothing about the old surface. Only a
   // longer valid ray passing close to the stored point can contradict it.
   const [ox,oy]=origin;
   const free=new Set();
   for(const [x,y,range] of cloud){
    const dx=(x-ox)/range,dy=(y-oy)/range;
    for(let d=.1;d<range-.13;d+=resolution/2){
     const id=key(ox+dx*d,oy+dy*d),cell=cells.get(id);
     if(!cell||cell.last===time||free.has(id))continue;
     const u=cell.point[0]-ox,v=cell.point[1]-oy;
     if(Math.abs(u*dy-v*dx)<.025&&u*dx+v*dy<range-.13)free.add(id);
    }
   }
   this.learned=[];
   for(const [id,cell] of cells){
    if(!continuous)cell.miss=0;
    if(free.has(id))cell.miss++;
    const expired=!cell.keep&&cell.last!==time&&(!continuous||time-cell.last>.6);
    if(expired||cell.miss>=(cell.keep?4:2)||cells.size>limit){
     if(cell.keep)this.cleared++;
     cells.delete(id);
    }else if(cell.keep)this.learned.push(cell.point);
   }
  }
 }
 return {Memory,resolution,valid};
})();
if(typeof module!=='undefined')module.exports=ScanMemory;
