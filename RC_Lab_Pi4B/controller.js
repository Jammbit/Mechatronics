"use strict";
// Isolated controller. No scene, room dimensions, starting coordinates or object types.
// Calibration data describe the car and its instruments, in SI units.
const {PI,sin,cos,tan,atan,atan2,sqrt,floor,ceil,abs,round,hypot,min,max}=Math;
const WB=.268,TRACK=.235,TYRE=.054,LIDAR=.188,TAU=2*PI,DEG=PI/180;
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
const footprint=[],bodyMargin=[];
for(let i=-5;i<=5;i++)for(let j=-5;j<=5;j++){
 if(hypot(i,j)<=4.56)footprint.push(i+SIDE*j);
 if(hypot(i,j)<=2.75)bodyMargin.push(i+SIDE*j);
}
const stop=()=>({speed:0,steer:0});
const ARRIVAL_RADIUS=.15;
function mapChanged(a,b){
 for(let i=0;i<a.length;i++)if(a[i]!==b[i])return true;
 return false;
}
function validate(s){
 if(!s||Object.keys(s).some(k=>!['time','ticks','gyroZ','rangeMM','rgba'].includes(k)))return false;
 return Number.isFinite(s.time)&&Number.isSafeInteger(s.ticks)&&Number.isFinite(s.gyroZ)&&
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
  this.odometer=[0,0,0];this.history=[];this.tracker=new ScanTracker();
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
 integrate(s){
  if(this.last!==null){
   const dt=s.time-this.last;
   if(dt<=0||dt>.15){this.fault=true;return}
   const a=s.gyroZ*dt;
   const ds=(s.ticks-this.ticks)*TAU*TYRE/1024+a*TRACK/2;
   this.p=predict(this.p,ds,a);this.travel+=abs(ds);this.v=ds/dt;
   // This continuous encoder and gyro estimate also supplies intra-sweep motion.
   this.odometer=predict(this.odometer,ds,a);
   // Compare achieved curvature to the previous requested curvature. Both
   // yaw and speed change sign when reversing. Ignore slow and braking samples.
   if(!this.manual&&abs(this.v)>.16&&this.command.speed*this.v>0){
    this.responseTime+=dt;
    if(this.responseTime>.08){
     const measured=atan(WB*s.gyroZ/this.v);
     const error=clamp(this.demand-measured,-.13,.13);
     if(abs(this.command.steer)<.499||this.command.steer*error<0)
      this.trim=clamp(this.trim+3.8*error*dt,-.115,.115);
    }
   }else this.responseTime=0;
   // Sustained understeer at full lock means future paths need wider bends.
   // Only measured turn rate and encoder speed set this flag, never a rig preset.
   const full=abs(this.command.steer)>.48&&abs(this.v)>.30&&this.responseTime>.12;
   if(full&&this.command.steer*s.gyroZ*this.v>0&&abs(this.v)>.68*abs(s.gyroZ))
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
  this.ticks=s.ticks;this.last=s.time;this.yaw=s.gyroZ;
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
  let usable=0;
  for(const d of mm)if(d>=X2.minMM&&d<=X2.maxMM)usable++;
  if(usable<.75*X2.count)return;
  const r=this.tracker;
  this.p=r.update(mm,this.p,t,this.history);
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
    if(!hit.has(k))hit.set(k,null);
   }
  }
  this.scanTime=t;this.scans++;this.cloud=cloud;this.origin=origin;this.front=front;
  for(const [k,point] of hit){
   let c=this.cells.get(k);
   if(!c){c={keep:false,seen:0,miss:0,start:t,last:t,first:this.p.slice()};this.cells.set(k,c)}
   if(point&&!c.point)c.point=point;
   c.last=t;c.seen++;c.miss=0;
   // Stationary observations are provisional until seen repeatedly from different poses.
   if(!c.keep&&c.seen>=7&&t-c.start>=1.2&&distance(c.first,this.p)>=.38){
    c.keep=true;this.promoted++;
   }
  }
  for(const [k,cell] of this.cells){
   if(!hit.has(k)&&free[k])cell.miss+=cell.point?this.clearEvidence(cell.point,origin,mm,c,s):1;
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
  if(!this.fault)this.integrate(s);
  if(this.fault){this.status='Sensor fault';return this.command=stop()}
  if(s.rgba){
   // Optical diagnostic only. No synthetic masks or identity information.
   let v=0;for(let i=0;i<s.rgba.length;i+=64)v+=s.rgba[i]*.21+s.rgba[i+1]*.72+s.rgba[i+2]*.07;
   this.luma=round(v*64/s.rgba.length);
  }
  if(s.rangeMM)this.observe(s.rangeMM,s.time);
  if(s.time-this.scanTime>.32){
   if(this.status!=='LiDAR timeout')this.redraw=true;
   this.tracker.reference=null;this.trim=0;
   this.status='LiDAR timeout';this.search=null;this.waiting=null;this.path=[];this.needPlan=!!this.goal;
   return this.command=stop();
  }
  if(this.stalled>.45){this.path=[];this.search=null;this.status='Motion stalled';this.goal=null;this.redraw=true;return this.command=stop()}
  return this.command=this.follow();
 }
 report(full=false){
  let data={cmd:this.command,status:this.status,est:this.p,v:this.v,ticks:this.ticks,yaw:this.yaw,
   odometer:this.odometer,radius:this.radius,trim:this.trim,corrections:this.tracker.corrections,
   matches:this.tracker.matches,shift:this.tracker.lastShift,
   travel:this.travel,front:this.front,plans:this.plans,scans:this.scans,cleared:this.cleared,
   age:this.last-this.scanTime,light:this.luma,goal:this.goal,manual:this.manual};
  if(full||this.redraw){
   const learned=[],recent=[],points=[];
   for(const [k,c] of this.cells){
    (c.keep?learned:recent).push(xy(k));
    if(c.point)points.push(c.point);
   }
   Object.assign(data,{learned,recent,points,cloud:this.cloud,origin:this.origin,path:this.path.map(p=>p.to),trail:this.trail});
   this.redraw=false;
  }
  return data;
 }
}

