function deskMesh(d){
 const legs=new Mesh(),top=new Mesh(),{x,y}=d;
 // Steel uprights, ferrules, feet, a laminated beech top and a narrow apron.
 for(const [cx,cy,r] of d.legs){
  legs.cyl([cx,cy,0],[cx,cy,.037],r,0x202932,10);
  legs.cyl([cx,cy,.037],[cx,cy,.718],r,0x304756,12,.48);
  for(const z of [.05,.62])legs.cyl([cx,cy,z],[cx,cy,z+.026],r+.0002,0xffb338,10);
  top.box([cx,cy,.709],[.045,.045,.02],0x27333e);
 }
 for(const sign of [-1,1]){
  top.box([x,y+sign*.30,.699],[1.14,.021,.042],0x344351);
  top.box([x+sign*.56,y,.699],[.021,.60,.042],0x344351);
 }
 top.box([x,y,.733],[1.24,.72,.032],0xb47644,.14);
 top.box([x,y,.748],[1.24,.72,.005],0xe4b478,.18);
 // Notebook and a pencil give the top scale in the external views.
 const a=rz(.18);
 top.box([x+.36,y+.08,.755],[.166,.221,.01],0xf5edda,0,a);
 top.box([x+.36,y+.08,.762],[.17,.224,.004],0x346179,.2,a);
 top.box([x+.35,y+.128,.765],[.10,.032,.001],0xfaedd9,0,a);
 top.cyl([x+.12,y+.16,.755],[x+.17,y-.016,.755],.004,0xf5a92f,6);
 top.cyl([x+.17,y-.016,.755],[x+.173,y-.028,.755],.004,0x67442a,6,.08,.0004);
 return {d,legs,top};
}
function makeRoom(boxes,desks){
 const layers=[];
 for(const b of walls.concat(bounds,boxes)){
  const m=new Mesh();
  layers.push({mesh:m,b});
  const [x,y,w,h,z,temp]=b,long=w>h,edge=bounds.includes(b);
  const mid=[x+w/2,y+h/2,z/2];
  m.box(mid,[w,h,z],temp?0xf49227:edge?0x778998:0x96a8b4);
  m.box([mid[0],mid[1],z-.016],[w+.004,h+.004,.034],temp?0xfdbc4f:0xd8e0e2,.14);
  m.box([mid[0],mid[1],.041],[w+.01,h+.01,.08],0x465262);
  m.box([mid[0],mid[1],z-.073],[w+.008,h+.008,.034],temp?black:edge?0xffffff:0xffb42f);
  for(let side of [0,1])for(let s of [0,1]){
   const len=side?h:w,num=ceil(len/.8);
   for(let j=0;j<=num;j++){
    const q=.028+(len-.056)*j/num;
    m.box([x+(side?w*s:q),y+(side?q:h*s),z/2],side?[.015,.023,z-.009]:[.023,.015,z-.009],edge?steel:graphite,.25);
   }
  }
  if(temp){
   m.box([mid[0],mid[1],z+.004],[.06,h,.008],graphite);
   m.box([mid[0],mid[1],z+.005],[w,.06,.008],graphite);
  }
 }
 const m=new Mesh();
 // Checkerboard finish pad, service markings and perimeter edge lines.
 for(let side of [0,1]){
  m.box([4.5,side?5.45:.15,.0006],[8.7,.022,.001],0xffb422);
  m.box([side?8.85:.15,2.8,.0006],[.022,5.32,.001],0xffb422);
 }
 for(let j=0;j<22;j++){
  const a=.34+j*.395;
  for(let y of [.23,5.37])m.box([a,y,.001],[.11,.035,.001],0xffffff);
 }
 for(let x of [.63,8.38])for(let i=0;i<2;i++)for(let j=0;j<10;j++)
  m.box([x+.068*i,2.50+.068*j,.001],[.068,.068,.001],(i+j)%2?0x465361:white);
 return {layers,marks:m,desks:desks.map(deskMesh)};
}
function obstructs(eye,center,b){
 // Cut away a foreground barrier if it hides the model in an external view.
 let lo=0,hi=1;
 const pad=.12,low=[b[0]-pad,b[1]-pad,0],high=[b[0]+b[2]+pad,b[1]+b[3]+pad,b[4]+.065];
 for(let i=0;i<3;i++){
  const diff=(eye[i]-center[i])||1e-10;
  const a=(low[i]-center[i])/diff,c=(high[i]-center[i])/diff;
  lo=max(lo,min(a,c));hi=min(hi,max(a,c));
 }
 return lo<hi;
}
function ensureRoom(sim){
 const key=JSON.stringify([sim.boxes,sim.desks]);
 if(key!==lastGroundKey){
  room=makeRoom(sim.boxes,sim.desks);
  ground=floorTexture(sim.boxes,sim.desks);lastGroundKey=key;
 }
}
const pivots=[
 ['X2 LiDAR',.188,0,.204,.22],['Camera',.323,0,.137,.085],
 ['Pi 4B',.086,.01,.142,.125],['Steering servo',.232,0,.092,.045],
 ['Battery',.134,-.048,.073,.048],['Motor + ESC',.07,.004,.078,.045],
 ['Encoder',0,.088,.064,0],['IMU',.099,-.043,.137,.125]
];
function drawCar(v,sim,explode=0,lite=false){
 const [x,y,a]=sim.pose,M=rz(a,[x,y,0]),draw=(mesh,z=0)=>v.mesh(mesh,join(M,frame([0,0,z*explode])));
 const turn=tan(sim.steer)/WB;
 if(!lite){
  draw(lower);draw(chassis);draw(servo,.045);draw(drive,.045);draw(pack,.048);draw(cameraBoard,.085);
  draw(deck,.125);draw(lidarBase,.196);
  v.mesh(scanner,join(M,rz(sim.spins,[LIDAR,0,.22*explode])));
  v.mesh(horn,join(M,rz(-1.24*sim.shaft,[.244,0,.057+.045*explode])));
  const links=new Mesh();
  for(let sign of [-1,1]){
   const pt=apply(rz(-1.24*sim.shaft,[.244,0,.057+.045*explode]),[0,sign*.025,0]);
   links.cyl(pt,[WB-.017,sign*.092-.014*sin(sim.steer),.055],.0022,silver,8,.55);
  }
  v.mesh(links,M);
 }else{draw(chassis);draw(pack);draw(deck);draw(lidarBase)}
 for(let i=0;i<4;i++){
  const sign=i%2===0?1:-1,steer=i<2?0:atan(WB*turn/(1-sign*TRACK*turn/2));
  const hub=rz(steer,[i>=2?WB:0,sign*(TRACK/2+explode*.085),TYRE]);
  v.mesh(wheel,join(M,join(hub,ry(sim.wheels[i]))));
 }
}
function render(v,sim,opt){
 ensureRoom(sim);
 const {mode,az,el,zoom,explode,laser,route}=opt, [x,y,a]=sim.pose;
 const fpv=mode==='camera',map=mode==='map',follow=mode==='follow';
 const center=offset(sim.pose,.134);
 if(fpv){
  const e=offset(sim.pose,.335),look=offset(sim.pose,1.335);v.aim([...e,.137],[...look,.045],59);
 }else if(map){
  v.aim([4.5,2.8,6.8],[4.5,2.8,0],2*atan(max(3.12,4.85*v.h/v.w)/6.8)/DEG,Y);
 }else{
  const b=follow?PI:a+az,angle=follow?.51:el,d=zoom*(follow?1.34:1+.56*explode);
  const focus=follow?offset(sim.pose,.35):center;
  const target=[...focus,.089+(follow?0:explode*.102)];
  const theta=follow?b+a:b;
  v.aim(add(target,[cos(theta)*cos(angle)*d,sin(theta)*cos(angle)*d,sin(angle)*d]),target,follow?49:37);
 }
 v.drawFloor(sim);
 v.mesh(room.marks);
 for(let layer of room.layers){
  if(map||fpv||!obstructs(v.eye,[...center,.075],layer.b))v.mesh(layer.mesh);
 }
 for(const {d,legs,top} of room.desks){
  if(!map)v.mesh(legs);
  // Hide a top only in external views when it would occlude the car.
  const f=(.71-.12)/(v.eye[2]-.12);
  const occludes=f>=0&&f<=1&&abs(lerp(center[0],v.eye[0],f)-d.x)<.73&&abs(lerp(center[1],v.eye[1],f)-d.y)<.5;
  if(fpv||(!map&&!occludes))v.mesh(top);
 }
 if(!fpv)drawCar(v,sim,explode,map);
 if(!fpv&&route){
  let prev=sim.pose;
  for(let seg of sim.path){
   const nxt=seg.to;
   v.stroke([prev[0],prev[1],.005],[nxt[0],nxt[1],.005],0x008d87,map?1:2,.84);
   prev=nxt;
  }
  for(let i=1;i<sim.trail.length;i++){
   let u=sim.trail[i-1],t=sim.trail[i];
   v.stroke([u[0],u[1],.004],[t[0],t[1],.004],0x3c688c,1,.55);
  }
  if(sim.goal)for(let i=0;i<40;i++){
   const t=i*TAU/40,j=t+TAU/40,[gx,gy]=sim.goal;
   v.stroke([gx+.16*cos(t),gy+.16*sin(t),.005],[gx+.16*cos(j),gy+.16*sin(j),.005],0xf45622,2);
  }
 }
 if(laser&&!fpv){
  const sensor=offset(sim.pose,LIDAR),z=laserZ+.22*explode;
  sim.cloud.forEach(([a,b,r],i)=>{
   const height=z-r*tan(X2.tilt);
   if(i%10===0)v.stroke([...sensor,z],[a,b,height],0x00968d,0,.36);
   if(r<RANGE)v.stroke([a,b,height],[a,b,height+.004],0x00ffe1,1,.92);
  });
 }
 return v.pix;
}

