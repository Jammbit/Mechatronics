// Physics and simulated instruments. Only instrument measurements cross the sensor port.
// An open desk is four independent cylinders at scanner height. The same
// primitives drive the ray intersections, body contact and rendered geometry.
function deskAt(x,y,diameter=.020){
 const legs=[];
 for(const dx of [-.56,.56])for(const dy of [-.30,.30])
  legs.push([x+dx,y+dy,diameter/2]);
 return {x,y,legs,bounds:[x-.62,y-.36,1.24,.72,.75]};
}
const deskCourse=(diameter=.020)=>[deskAt(2.42,4.22,diameter),deskAt(4.16,2.70,diameter)];
const laserZ=.155+.0503-.0079,tiltCos=cos(X2.tilt);
function beam(x,y,dx,dy,objects,desks=[]){
 let r=min(dx>0?(9-x)/dx:dx<0?-x/dx:1e5,dy>0?(5.6-y)/dy:dy<0?-y/dy:1e5);
 for(const b of objects){
  const u=(b[0]-x)/(dx||1e-12),v=(b[0]+b[2]-x)/(dx||1e-12),
        w=(b[1]-y)/(dy||1e-12),z=(b[1]+b[3]-y)/(dy||1e-12);
  const enter=max(min(u,v),min(w,z)),leave=min(max(u,v),max(w,z));
  if(enter>=0&&enter<=leave&&enter<r)r=enter;
 }
 for(const desk of desks)for(const [cx,cy,radius] of desk.legs){
  const u=cx-x,v=cy-y,along=u*dx+v*dy,cross=u*dy-v*dx;
  if(along<=0||along-radius>=r||abs(cross)>radius)continue;
  r=min(r,along-sqrt(max(0,radius*radius-cross*cross)));
 }
 return r/tiltCos;
}
const perTick=X2.samplesPerSecond/60,turnTicks=X2.count/perTick;
// Indoor, bright diffuse targets. Bias sign and jitter are modelling choices.
// Beyond 6 m the relative-error curve is an extrapolation.
function rawRange(distance,jitter,biasGain=1){
 if(distance<X2.minMM/1000||distance>RANGE)return 0;
 const bias=distance<=1?20:35*distance;
 return clamp(round(distance*1000+bias*biasGain+jitter*(1+distance*.45)),X2.minMM,X2.maxMM);
}
class Rig{
 constructor({play=6,disturbance=1,seed=42}={}){
  // Mechanical settings exist only on the instrument/physics side.
  this.play=play;this.disturbance=disturbance;this.seed=seed;
  this.boxes=[];this.desks=[];this.lidarOn=true;this.reset();
 }
 reset(){
  this.pose=home.slice();this.steer=0;this.speed=0;this.spins=0;this.wheels=[0,0,0,0];
  this.t=0;this.frame=0;this.yawRate=0;this.nextCamera=0;this.contacts=0;
  this.scanRng=(this.seed^0x9167adf3)||1;this.sweep=null;this.complete=null;
  // This unit's signed bias differs from the nominal bench curve.
  this.biasGain=1+.08*sin(this.seed*1.78);
  this.initial=true;
  this.shaft=0;this.rack=0;this.request=0;this.wheelSpeed=0;this.slip=0;
  this.skid=0;this.pull=0;this.load=0;this.rng=this.seed||1;
 }
 noise(){
  let n=this.rng;n^=n<<13;n^=n>>>17;n^=n<<5;this.rng=n;
  return (n>>>0)/2147483648-1;
 }
 triggerSlip(){
  // A short patch of poor traction. Distance-based so a stopped car stays put.
  this.skid=.32;
 }
 toggleDesk(x,y,diameter=.020){
  const at=this.desks.findIndex(d=>abs(x-d.x)<=.62&&abs(y-d.y)<=.36);
  if(at>=0){this.desks.splice(at,1);return true}
  const d=deskAt(round(x*100)/100,round(y*100)/100,diameter);
  const [a,b,w,h]=d.bounds;
  if(a<0||b<0||a+w>9||b+h>5.6||
   walls.concat(this.boxes,this.desks.map(t=>t.bounds)).some(o=>
    a<o[0]+o[2]&&a+w>o[0]&&b<o[1]+o[3]&&b+h>o[1])||
   d.legs.some(l=>distance(l,this.pose)<.95||distance(l,home)<.95))return false;
  this.desks.push(d);return true;
 }
 toggleBox(x,y){
  const at=this.boxes.findIndex(b=>x>=b[0]&&x<=b[0]+b[2]&&y>=b[1]&&y<=b[1]+b[3]);
  if(at>=0)this.boxes.splice(at,1);
  else{
   x=clamp(round(x*10)/10,.3,8.7);y=clamp(round(y*10)/10,.3,5.3);
   if(distance([x,y],this.pose)<.95||distance([x,y],home)<.95||
    walls.concat(this.boxes,this.desks.map(d=>d.bounds)).some(b=>x+.25>b[0]&&x-.25<b[0]+b[2]&&y+.25>b[1]&&y-.25<b[1]+b[3]))return false;
   this.boxes.push([x-.25,y-.25,.5,.5,.34,true]);
  }
  return true;
 }
 contact(p){
  for(const x of [0,.09,.18,.27]){
   const [a,b]=offset(p,x);
   if(a<.15||a>8.85||b<.15||b>5.45)return true;
   for(const d of this.desks)for(const [x,y,r] of d.legs)
    if((a-x)**2+(b-y)**2<(.15+r)**2)return true;
   for(const r of walls.concat(this.boxes)){
    if(hypot(a-clamp(a,r[0],r[0]+r[2]),b-clamp(b,r[1],r[1]+r[3]))<.15)return true;
   }
  }
  return false;
 }
 tick(cmd){
  const before=this.pose;
  this.advance(cmd);
  this.initial=false;this.complete=null;
  const at=((this.frame-1)%turnTicks)*perTick;
  if(!at)this.sweep=new Uint16Array(X2.count);
  if(!this.lidarOn)this.sweep=null;
  if(!this.sweep)return; // Discard a partial revolution after a disconnect.
  this.scanPart(before,this.pose,at,perTick);
  if(at+perTick===X2.count)this.complete=this.sweep;
 }
 advance(cmd){
  const dt=1/60,f=this.disturbance;
  this.t=++this.frame/60;this.spins=-this.t*TAU*X2.hz;
  this.pull=clamp(.955*this.pull+.18*this.noise(),-1,1);
  this.load=clamp(.96*this.load+.15*this.noise(),-1,1);
  // Play operator. The shaft can move across the gap without moving the rack.
  // The previous rack position determines which side is engaged after a reversal.
  this.request=clamp(cmd.steer,-.50,.50);
  this.shaft=approach(this.shaft,this.request,dt*(5-.6*f));
  const halfGap=.5*this.play*DEG;
  this.rack=clamp(this.rack,this.shaft-halfGap,this.shaft+halfGap);
  const pull=f*DEG*(1.1+1.6*this.pull+.65*sin(1.7*this.t));
  this.steer=clamp(this.rack+pull,-.50,.50);

  // Driven wheel speed and vehicle speed diverge under acceleration, braking
  // and cornering. The encoder measures a wheel, including its excess rotation.
  const demand=clamp(cmd.speed,-.65,1.15)*(1+f*(.07*this.load+.045*sin(3.6*this.t)));
  const braking=abs(demand)<abs(this.wheelSpeed)||demand*this.wheelSpeed<0;
  const accelerating=abs(demand)>abs(this.wheelSpeed)+.04;
  this.wheelSpeed=approach(this.wheelSpeed,demand,dt*(braking?3:1.7)*(1+.20*f*this.load));
  const roll=this.wheelSpeed*dt,pulse=sin(PI*this.skid/.32);
  this.skid=max(0,this.skid-abs(roll));
  this.slip=roll===0?0:clamp(f*(.038+.018*sin(2.1*this.t)+.032*abs(this.steer)
            +(accelerating?.046:braking?-.052:0))+.19*pulse,-.14,.34);
  this.speed=this.wheelSpeed*(1-this.slip);
  const d=this.speed*dt,side=d*(f*(.018*this.pull+.013*sin(2.7*this.t)-.054*this.steer)+.26*pulse);
  const a=d*tan(this.steer)*(1-.035*f)/WB,next=predict(this.pose,d,a);
  next[0]-=side*sin(this.pose[2]+a*.5);next[1]+=side*cos(this.pose[2]+a*.5);
  // Contact changes only physics. The controller never gets a collision flag.
  if(this.contact(next)){this.wheelSpeed=0;this.speed=0;this.yawRate=0;this.contacts++;return}
  this.pose=next;this.yawRate=a/dt;
  for(let i=0;i<4;i++){
   const delta=a*(i%2===0?1:-1)*TRACK/2;
   this.wheels[i]+=(i<2?roll-delta:Math.sign(d)*hypot(d-delta,a*WB+side))/TYRE;
  }
 }
 scanPart(before,after,at,n){
  const objects=walls.concat(this.boxes);
  for(let j=0;j<n;j++){
   const f=(j+.5)/n,i=at+j,yaw=lerp(before[2],after[2],f);
   const x=lerp(before[0],after[0],f)+LIDAR*cos(yaw);
   const y=lerp(before[1],after[1],f)+LIDAR*sin(yaw);
   const a=yaw+i*X2.step;
   const d=beam(x,y,cos(a),sin(a),objects,this.desks);
   let v=this.scanRng;v^=v<<13;v^=v>>>17;v^=v<<5;this.scanRng=v;
   this.sweep[i]=rawRange(d,(v>>>0)/2147483648-1,this.biasGain);
  }
 }
 sample(camera){
  const packet={time:this.t,ticks:round(this.wheels[0]/TAU*1024),gyroZ:round(this.yawRate*1.002*1e4)/1e4};
  if(this.initial&&this.lidarOn){
   // A full stationary revolution just before launch. Subsequent packets
   // contain 10 intervals of 50 sequential samples and the end timestamp.
   this.sweep=new Uint16Array(X2.count);this.scanPart(this.pose,this.pose,0,X2.count);
   this.complete=this.sweep;
  }
  this.initial=false;
  if(this.complete&&this.lidarOn)packet.rangeMM=this.complete;
  this.complete=null;
  if(this.t+1e-8>=this.nextCamera){
   this.nextCamera+=1/7;
   if(camera)packet.rgba=camera();
  }
  return packet;
 }
}

