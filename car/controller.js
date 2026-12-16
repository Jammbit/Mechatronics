'use strict';
const X2=require('./x2.js');
const {sin,cos,atan,sqrt,abs,round,hypot,min,max}=Math;
const {WB,LIDAR,DEG,RMIN,YAWSTEP,STEP,RANGE,clamp,distance,
 offset,predict,SIDE,key,xy,valid,ARRIVAL_RADIUS}=require('./geometry.js');
const {Tracker}=require('./motion.js');
const {plan}=require('./planner.js');
const {ScanTracker,usableRange,ranges}=require('./fusion.js');

const footprint=[],bodyMargin=[];
// At 10 degrees, the 13 cm range margin spans just 2.3 cm across a surface.
const minIncidence=sin(10*DEG);
for(let i=-5;i<=5;i++)for(let j=-5;j<=5;j++){
 if(hypot(i,j)<=4.56)footprint.push(i+SIDE*j);
 if(hypot(i,j)<=2.75)bodyMargin.push(i+SIDE*j);
}
const stop=()=>({speed:0,steer:0});
function mapChanged(a,b){
 for(let i=0;i<a.length;i++)if(a[i]!==b[i])return true;
 return false;
}
function validate(s){
 if(!s||Object.keys(s).some(k=>!['time','ticks','gyroZ','rangeMM','rgba'].includes(k)))return false;
 return Number.isFinite(s.time)&&(s.ticks==null||Number.isSafeInteger(s.ticks))&&
  (s.gyroZ==null||Number.isFinite(s.gyroZ))&&
  (!('rangeMM'in s)||(s.rangeMM instanceof Uint16Array&&s.rangeMM.length===X2.count))&&
  (!('rgba'in s)||(s.rgba instanceof Uint8ClampedArray&&s.rgba.length===512*210*4));
}
class Brain{
 constructor(saved=[]){
  this.cells=new Map();
  for(const entry of saved){
   const [k,x,y]=Array.isArray(entry)?entry:[entry];
   if(!Number.isInteger(k)||k<0||k>=SIDE*SIDE)continue;
   const point=Number.isFinite(x)&&Number.isFinite(y)&&key(x,y)===k?[x,y]:null;
   this.cells.set(k,{keep:true,seen:12,miss:0,start:0,last:0,first:[0,0],point});
  }
  this.reset();
 }
 reset(){
  for(let [k,c] of this.cells)if(!c.keep)this.cells.delete(k);else{c.last=0;c.miss=0}
  this.p=[0,0,0];this.path=[];this.trail=[[0,0,0]];this.goal=null;
  this.motion=new Tracker();this.odometer=this.motion.pose;this.history=[];this.tracker=new ScanTracker();
  this.free=new Uint8Array(SIDE*SIDE);
  this.radius=RMIN;this.arc=STEP;
  this.trim=0;this.demand=0;this.responseTime=0;this.saturated=0;
  this.travel=0;this.yaw=0;this.v=0;this.last=null;this.scanTime=-Infinity;this.ticks=0;
  this.grid=new Uint8Array(SIDE*SIDE);this.grid.tight=false;this.cloud=[];this.origin=[LIDAR,0];
  this.redraw=true;this.needPlan=false;this.status='Ready';this.manual=false;
  this.plans=0;this.scans=0;this.cleared=0;this.promoted=0;this.front=RANGE;this.luma=null;
  this.search=null;this.waiting=null;this.command=stop();this.stalled=0;this.fault=false;
 }
 saved(){
  const out=[];
  for(const [k,c] of this.cells)if(c.keep)out.push(c.point?[k,...c.point]:k);
  return out;
 }
 operator(m){
  this.search=null;this.waiting=null;
  this.trim=0;this.demand=0;this.responseTime=0;this.saturated=0;
  if(m.action==='start'||m.action==='forget'){
   if(m.action==='forget')this.cells.clear();
   this.reset();
  }
  if(m.action==='manual'){
   this.manual=true;this.goal=null;this.path=[];this.command=stop();this.status='Manual';this.needPlan=false;
  }else if(m.action==='goal'&&Array.isArray(m.goal)&&m.goal.length===2&&m.goal.every(Number.isFinite)){
   if(this.grid.tight)this.inflate(false);
   this.manual=false;this.goal=m.goal.slice();this.path=[];this.needPlan=true;
   this.command=stop();this.status='Planning';this.stalled=0;
  }
  this.redraw=true;
 }
 integrate(s,cloud){
  if(this.last!==null&&s.time<=this.last){this.fault=true;return}
  const m=this.motion;
  m.update(s,cloud);
  const [x,y,a]=m.pose;
  this.p=[this.p[0]+(x-this.odometer[0]),this.p[1]+(y-this.odometer[1]),a];
  this.odometer=m.pose;this.travel=m.travel;this.v=m.speed;this.yaw=m.yaw;
  this.ticks=m.encoder?.ticks??null;
  if(this.last!==null){
   const dt=s.time-this.last;
   // Compare achieved curvature to the previous requested curvature. Both
   // yaw and speed change sign when reversing. Ignore slow and braking samples.
   if(m.ready&&!this.manual&&abs(this.v)>.16&&this.command.speed*this.v>0){
    this.responseTime+=dt;
    if(this.responseTime>.08){
     const measured=atan(WB*this.yaw/this.v);
     const error=clamp(this.demand-measured,-.13,.13);
     if(abs(this.command.steer)<.499||this.command.steer*error<0)
      this.trim=clamp(this.trim+3.8*error*dt,-.115,.115);
    }
   }else this.responseTime=0;
   // Sustained understeer at full lock means future paths need wider bends.
   // Use only the selected turn rate and speed.
   const full=abs(this.command.steer)>.48&&abs(this.v)>.30&&this.responseTime>.12;
   if(full&&this.command.steer*this.yaw*this.v>0&&abs(this.v)>.68*abs(this.yaw))
    this.saturated++;
   else this.saturated=0;
   if(this.saturated>=6&&this.radius===RMIN){
    this.radius=.72;this.needPlan=true;
   }
   if(abs(this.v)>.02||abs(this.command.speed)<.1)this.stalled=0;else this.stalled+=dt;
   if(distance(this.p,this.trail.at(-1))>.045){
    this.trail.push(this.p.slice());if(this.trail.length>1200)this.trail.shift();
   }
  }
  this.last=s.time;
  if(!m.encoder||!m.gyro){this.history=[];return}
  this.history.push({time:s.time,pose:this.odometer});
  while(this.history.length>2&&this.history[1].time<=s.time-1/X2.hz)this.history.shift();
 }
 // A ray through a neighbouring part of a 10 cm cell can easily miss a
 // slender surface. Count a miss only if a valid, longer measured ray went
 // within 4 mm of the stored point. Where the angular spacing leaves gaps
 // larger than 9 mm require a near-direct retrace within 2 mm.
 clearEvidence(point,origin,mm,c,s){
  const tx=point[0]-origin[0],ty=point[1]-origin[1],r=this.tracker;
  const x=tx*c+ty*s,y=-tx*s+ty*c;
  for(let i=0;i<mm.length;i++){
   if(!usableRange(mm[i]))continue;
   const dx=r.px[i]-r.ox[i],dy=r.py[i]-r.oy[i],d=ranges[mm[i]];
   const u=x-r.ox[i],v=y-r.oy[i],dot=u*dx+v*dy;
   if(dot<=0||dot>=d*(d-.13))continue;
   const spacing=dot*abs(X2.step)/d;
   const tolerance=spacing>.009 ? .002 : .004;
   // Distant negative observations carry less weight. A later hit always
   // resets this score. Wider ray gaps leave more room for a missed post.
   if(abs(u*dy-v*dx)<tolerance*d)return min(1,.010/spacing);
  }
  return 0;
 }
 pointKey(p){
  const k=key(...p);
  for(let y=-1;y<=1;y++)for(let x=-1;x<=1;x++){
   const id=k+y*SIDE+x,q=this.cells.get(id)?.point;
   if(q&&distance(p,q)<.055)return id;
  }
  return k;
 }
 inflate(tight){
  this.grid.fill(0);this.grid.tight=tight;
  const mask=tight?bodyMargin:footprint;
  for(const k of this.cells.keys())for(const f of mask)this.grid[k+f]=1;
 }
 observe(mm,t){
  const r=this.tracker;
  this.p=r.update(mm,this.p,t,this.history,this.history.length>1);
  // Hits and free traversals are each counted at most once per cell per scan.
  const hit=new Map(),free=this.free,cloud=[],origin=offset(this.p,LIDAR);
  const c=cos(this.p[2]),s=sin(this.p[2]);
  free.fill(0);
  let front=RANGE,first=0;
  for(let i=0;i<mm.length;i++){
   const d=ranges[mm[i]];
   if(!d)continue;
   const x=origin[0]+c*r.px[i]-s*r.py[i],y=origin[1]+s*r.px[i]+c*r.py[i];
   if(min(i,mm.length-i)*abs(X2.step)<=12*DEG)front=min(front,d);
   cloud.push([x,y,d]);
   if(!usableRange(mm[i]))continue;
   const a=origin[0]+c*r.ox[i]-s*r.oy[i],b=origin[1]+s*r.ox[i]+c*r.oy[i];
   const dx=(x-a)/d,dy=(y-b)/d;
   for(let j=.11;j<d-.13;j+=.05)free[key(a+dx*j,b+dy*j)]=1;
   // Find compact foreground clusters, including a single return between
   // two depth jumps. Keep all other points as ordinary occupied cells.
   if(!i||!usableRange(mm[i-1])||abs(mm[i]-mm[i-1])>85)first=i;
   if(i+1<mm.length&&usableRange(mm[i+1])&&abs(mm[i+1]-mm[i])<=85)continue;
   const left=mm[first-1],right=mm[i+1];
   const narrow=(!left||left>mm[first]+85)&&(!right||right>mm[i]+85)&&
      hypot(r.px[i]-r.px[first],r.py[i]-r.py[first])<.075;
   if(narrow){
    const u=(r.px[first]+r.px[i])/2,v=(r.py[first]+r.py[i])/2;
    const p=[origin[0]+c*u-s*v,origin[1]+s*u+c*v];
    hit.set(this.pointKey(p),p);
   }else for(let j=first;j<=i;j++){
    const k=key(origin[0]+c*r.px[j]-s*r.py[j],origin[1]+s*r.px[j]+c*r.py[j]);
    // Keep the observed span inside this cell for the map display. The
    // planner still gets just one occupancy update per cell per sweep.
    let face=hit.get(k);
    if(Array.isArray(face))continue; // A narrow cluster takes precedence.
    if(!face){face={start:j,end:j};hit.set(k,face)}
    face.end=j;
    if(face.normal===undefined&&(r.nx[j]||r.ny[j]))face.normal=j;
   }
  }
  this.scanTime=t;this.scans++;this.cloud=cloud;this.origin=origin;this.front=front;
  for(const [k,reading] of hit){
   let cell=this.cells.get(k);
   if(!cell){cell={keep:false,seen:0,miss:0,start:t,last:t,first:this.p.slice()};this.cells.set(k,cell)}
   if(Array.isArray(reading)){
    if(!cell.point)cell.point=reading;
   }else{
    const {start,end,normal}=reading;
    const u=(r.px[start]+r.px[end])/2,v=(r.py[start]+r.py[end])/2;
    // Smooth the midpoint across sweeps. At grazing angles a single
    // return can land at either extreme of the observed span.
    const x=origin[0]+c*u-s*v,y=origin[1]+s*u+c*v;
    if(!cell.surface)cell.surface=[x,y];
    else{
     const weight=1/min(cell.seen+1,5);
     cell.surface[0]+=(x-cell.surface[0])*weight;
     cell.surface[1]+=(y-cell.surface[1])*weight;
    }
    if(normal!==undefined){
     // Rotate the scan matcher's normal into the same launch frame as the grid.
     cell.nx=c*r.nx[normal]-s*r.ny[normal];
     cell.ny=s*r.nx[normal]+c*r.ny[normal];
    }
   }
   cell.last=t;cell.seen++;cell.miss=0;
   // Stationary observations are provisional until seen repeatedly from different poses.
   if(!cell.keep&&cell.seen>=7&&t-cell.start>=1.2&&distance(cell.first,this.p)>=.38){
    cell.keep=true;this.promoted++;
   }
  }
  for(const [k,cell] of this.cells){
   if(!hit.has(k)&&free[k]){
    if(cell.point)cell.miss+=this.clearEvidence(cell.point,origin,mm,c,s);
    else if(cell.nx!==undefined){
     // A grazing ray can cross a corner of the cell without crossing the
     // surface. Do not count a miss within 10 degrees of its tangent.
     const [x,y]=cell.surface,dx=x-origin[0],dy=y-origin[1];
     if(abs(dx*cell.nx+dy*cell.ny)>=minIncidence*hypot(dx,dy))cell.miss++;
    }else cell.miss++;
   }
   if(cell.miss>=(cell.keep||cell.point?4:2)||(!cell.keep&&t-cell.last>4.5)){
    this.cells.delete(k);if(cell.keep)this.cleared++;
    continue;
   }
  }
  this.inflate(this.grid.tight);
  if(this.goal&&!this.manual&&this.status!=='Arrived'){
   if(this.path.length&&(!valid(this.goal,this.grid)||this.path.some(s=>!valid(s.to,this.grid))))this.needPlan=true;
   // Only retry a failed search when the measured map or position changes.
   if(this.waiting){
    const old=this.waiting;
    if(this.status==='Goal blocked')this.needPlan=valid(this.goal,this.grid);
    else if(this.status==='Low clearance')this.needPlan=valid(this.p,this.grid);
    else this.needPlan=distance(old.pose,this.p)>.025||abs(old.pose[2]-this.p[2])>.05||
      mapChanged(old.grid,this.grid);
   }
  }
  this.redraw=true;
 }
 route(){
  if(!this.search){
   this.plans++;this.needPlan=false;this.waiting=null;this.path=[];
   this.status='Planning';this.redraw=true;
   const pose=this.p.slice(),grid=this.grid.slice();
   grid.tight=this.grid.tight;
   this.arc=this.radius*YAWSTEP;
   this.search={pose,grid,work:plan(pose,this.goal,grid,this.arc)};
  }
  const {pose,grid,work}=this.search;
  const step=work.next();
  if(!step.done)return;
  this.search=null;this.redraw=true;
  const {segments,error}=step.value;
  if(error&&!grid.tight&&Array.from(this.cells.values()).some(cell=>cell.point)){
   // The broad circular clearance can seal an otherwise passable aisle.
   // Retry once with overlapping body discs at each sampled pose.
   this.inflate(true);this.needPlan=true;return;
  }
  if(error){this.status=error;this.waiting={pose,grid};return}
  for(const s of segments)for(let j=1;j<=6;j++)
   this.path.push({to:predict(s.from,this.arc*j*s.d/6,s.turn*YAWSTEP*j*s.d/6),d:s.d});
  // Movement and new ranges may have invalidated a search spanning multiple ticks.
  if(!valid(this.goal,this.grid)||!valid(this.p,this.grid)||distance(pose,this.p)>.08||abs(pose[2]-this.p[2])>.14||
     this.path.some(s=>!valid(s.to,this.grid))){
   this.path=[];this.needPlan=true;return;
  }
  this.status=this.path.length?'Navigating':'Arrived';
 }
 follow(){
  if(this.manual){this.status='Manual';return stop()}
  if(!this.goal)return stop();
  if(distance(this.p,this.goal)<ARRIVAL_RADIUS){
   if(this.status!=='Arrived')this.redraw=true;
   this.path=[];this.search=null;this.waiting=null;this.needPlan=false;this.status='Arrived';return stop()
  }
  if(this.needPlan||this.search)this.route();
  if(!this.path.length)return stop();
  // Follow the curve from measured odometry. Never copy planned points into p.
  while(this.path.length){
   const {to,d}=this.path[0],gap=distance(this.p,to);
   const along=(to[0]-this.p[0])*cos(to[2])+(to[1]-this.p[1])*sin(to[2]);
   if(gap>=.048&&(gap>.10||d*along>.02||this.path[1]?.d!==d))break;
   this.path.shift();
  }
  if(!this.path.length||distance(this.p,this.path[0].to)>.19){
   this.needPlan=true;return stop();
  }
  const dir=this.path[0].d;
  let n=1;
  while(n<this.path.length&&this.path[n].d===dir)n++;
  const aim=this.path[min(n-1,5)].to,dx=aim[0]-this.p[0],dy=aim[1]-this.p[1];
  const side=-dx*sin(this.p[2])+dy*cos(this.p[2]);
  const curv=clamp(2*side/max(.003,dx*dx+dy*dy),-2.02,2.02);
  const room=distance(this.p,this.path[0].to)+(n-1)*this.arc/6;
  const speed=min(dir>0?(this.grid.tight?.42:.78):.36,.8-abs(curv)*.13,sqrt(max(0,3.2*(room-.026))));
  this.status='Navigating';
  const demand=atan(curv*WB);
  if(abs(this.demand-demand)>.1)this.responseTime=0;
  this.demand=demand;
  return {speed:dir*speed,steer:clamp(demand+this.trim,-.50,.50)};
 }
 sense(s){
  if(!validate(s))this.fault=true;
  let cloud;
  if(!this.fault&&s.rangeMM){
   let usable=0;
   cloud=[];
   for(let i=0;i<X2.count;i++){
    const mm=s.rangeMM[i];
    if(mm>=X2.minMM&&mm<=X2.maxMM)usable++;
    if(usableRange(mm))cloud.push([ranges[mm]*cos(i*X2.step),ranges[mm]*sin(i*X2.step)]);
   }
   if(usable<.75*X2.count)cloud=undefined;
  }
  if(!this.fault)this.integrate(s,cloud);
  if(this.fault){this.status='Sensor fault';return this.command=stop()}
  if(s.rgba){
   // Optical diagnostic only. No synthetic masks or identity information.
   let v=0;for(let i=0;i<s.rgba.length;i+=64)v+=s.rgba[i]*.21+s.rgba[i+1]*.72+s.rgba[i+2]*.07;
   this.luma=round(v*64/s.rgba.length);
  }
  if(cloud&&(this.motion.ready||!this.scans))this.observe(s.rangeMM,s.time);
  if(s.time-this.scanTime>.32){
   if(this.status!=='LiDAR timeout')this.redraw=true;
   this.tracker.reference=null;this.trim=0;
   this.status='LiDAR timeout';this.search=null;this.waiting=null;this.path=[];this.needPlan=!!this.goal;
   return this.command=stop();
  }
  if(!this.motion.ready){
   this.status='Waiting for motion';this.path=[];this.search=null;this.needPlan=!!this.goal;
   return this.command=stop();
  }
  if(this.status==='Waiting for motion'||this.status==='LiDAR timeout')this.status='Ready';
  if(this.stalled>.45){this.path=[];this.search=null;this.status='Motion stalled';this.goal=null;this.redraw=true;return this.command=stop()}
  return this.command=this.follow();
 }
 report(full=false){
  const data=this.snapshot(full||this.redraw);
  this.redraw=false;
  return data;
 }
 // The display can read a complete frame without consuming another caller's map update.
 snapshot(full=true,measured=false){
  let data={cmd:this.command,status:this.status,est:this.p,v:this.v,ticks:this.ticks,yaw:this.yaw,
   sources:this.motion.sources,odometer:this.odometer,radius:this.radius,trim:this.trim,corrections:this.tracker.corrections,
   matches:this.tracker.matches,shift:this.tracker.lastShift,
   travel:this.travel,front:this.front,plans:this.plans,scans:this.scans,cleared:this.cleared,
   age:this.last-this.scanTime,light:this.luma,goal:this.goal,manual:this.manual};
  if(full){
   const learned=[],recent=[],points=[];
   for(const [k,c] of this.cells){
    const pos=measured&&(c.point||c.surface);
    (c.keep?learned:recent).push(pos||xy(k));
    if(c.point)points.push(c.point);
   }
   Object.assign(data,{learned,recent,points,cloud:this.cloud,origin:this.origin,path:this.path.map(p=>p.to),trail:this.trail});
  }
  return data;
 }
}


module.exports={Brain};
