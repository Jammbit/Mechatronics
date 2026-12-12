// Compact software 3D renderer. Shared by the browser app and the offline frame recorder.
// Camera-space near clipping, perspective-correct inverse depth, directional shading and contact shadows.
const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]];
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const mul=(a,s)=>[a[0]*s,a[1]*s,a[2]*s];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const unit=a=>mul(a,1/(sqrt(dot(a,a))||1));
const X=[1,0,0],Y=[0,1,0],Z=[0,0,1],O=[0,0,0];
const frame=(o=O,x=X,y=Y,z=Z)=>[o,x,y,z];
const rz=(t,o=O)=>frame(o,[cos(t),sin(t),0],[-sin(t),cos(t),0],Z);
const ry=(t,o=O)=>frame(o,[cos(t),0,-sin(t)],Y,[sin(t),0,cos(t)]);
const rx=(t,o=O)=>frame(o,X,[0,cos(t),sin(t)],[0,-sin(t),cos(t)]);
const rot=(m,p)=>[m[1][0]*p[0]+m[2][0]*p[1]+m[3][0]*p[2],m[1][1]*p[0]+m[2][1]*p[1]+m[3][1]*p[2],m[1][2]*p[0]+m[2][2]*p[1]+m[3][2]*p[2]];
const apply=(m,p)=>add(m[0],rot(m,p));
const join=(m,n)=>[apply(m,n[0]),rot(m,n[1]),rot(m,n[2]),rot(m,n[3])];
const facing=(p,q)=>{
 let z=unit(sub(q,p)),x=unit(cross(abs(z[2])>.99?Y:Z,z));return frame(p,x,cross(z,x),z);
};
const rgba=(r,g,b)=>0xff000000|(min(255,b)<<16)|(min(255,g)<<8)|min(255,r);
const shade=(c,k)=>rgba((c>>16)*k,((c>>8)&255)*k,(c&255)*k);
const light=unit([-.46,-.65,1.1]), near=.018;
class Mesh {
 constructor(){this.tris=[]}
 tri(a,b,c,col,gloss=0){
  const n=unit(cross(sub(b,a),sub(c,a)));
  this.tris.push({a,b,c,n,col,gloss});
 }
 quad(a,b,c,d,color,g){this.tri(a,b,c,color,g);this.tri(a,c,d,color,g)}
 box(p,size,c,g=0,orient=frame()){
  const [x,y,z]=mul(size,.5),v=[];
  for(let i=0;i<8;i++)v.push(add(p,rot(orient,[(i&1)?x:-x,(i&2)?y:-y,(i&4)?z:-z])));
  for(const [a,b,h,d] of [[0,2,3,1],[4,5,7,6],[0,1,5,4],[1,3,7,5],[3,2,6,7],[2,0,4,6]])this.quad(v[a],v[b],v[h],v[d],c,g);
 }
 cyl(a,b,r,c,n=14,g=.12,r2=r){
  const f=facing(a,b);
  let u=mul(f[1],r),v=mul(f[1],r2);
  for(let i=1;i<=n;i++){
   const t=i*TAU/n,rad=rot(f,[cos(t),sin(t),0]),s=mul(rad,r),q=mul(rad,r2);
   const p0=add(a,u),p1=add(a,s),p2=add(b,q),p3=add(b,v);
   this.quad(p0,p1,p2,p3,c,g);this.tri(a,p1,p0,c,g);this.tri(b,p3,p2,c,g);u=s;v=q;
  }
 }
 ring(p,axis,r,tube,col,n=30,m=7,g=.15){
  const f=facing(p,add(p,axis));
  const point=(a,b)=>apply(f,[(r+tube*cos(b))*cos(a),(r+tube*cos(b))*sin(a),tube*sin(b)]);
  for(let i=0;i<n;i++)for(let j=0;j<m;j++){
   const a=TAU*i/n,b=TAU*j/m,da=TAU/n,db=TAU/m;
   this.quad(point(a,b),point(a+da,b),point(a+da,b+db),point(a,b+db),col,g);
  }
 }
 cable(arr,r,c,n=7){for(let i=1;i<arr.length;i++)this.cyl(arr[i-1],arr[i],r,c,n,.13)}
}
const groundW=1440, groundH=896;
function floorTexture(extras,desks=[]){
 const a=new Uint32Array(groundW*groundH);
 for(let j=0;j<groundH;j++)for(let i=0;i<groundW;i++){
  const major=(i%160<2||j%160<2),minor=i%40===0||j%40===0;
  let c=major?178:minor?197:208;
  c+=((i*137+j*547+(i^j)*147)%13)*.38;
  if(min(i,j,groundW-i,groundH-j)<22)c=168;
  if((i%160<3&&abs((j+10)%160-10)<10)||(j%160<3&&abs((i+10)%160-10)<10))c=126;
  a[j*groundW+i]=rgba(c-5,c+1,c+3);
 }
 for(const [x,y,w,h,z] of walls.concat(bounds,extras)){
  for(let j=max(0,floor((y-.26)*160));j<min(groundH,(y+h+.48)*160);j++){
   for(let i=max(0,floor((x-.26)*160));i<min(groundW,(x+w+.45)*160);i++){
    const u=i/160-x,v=j/160-y;
    const d=hypot(u-clamp(u,0,w),v-clamp(v,0,h));
    let shadow=0;
    for(let k=0;k<7;k++){
     const s=k*z/6;
     const dx=u-s*.40,dy=v-s*.55;
     shadow=max(shadow,clamp(1-hypot(dx-clamp(dx,0,w),dy-clamp(dy,0,h))/(.02+s*.14),0,1));
    }
    const idx=i+j*groundW,p=a[idx],f=1-.3*Math.exp(-d*16)-.16*shadow;
    a[idx]=rgba((p&255)*f,((p>>8)&255)*f,((p>>16)&255)*f);
   }
  }
 }
 for(const d of desks){
  // A raised tabletop casts a soft offset shadow. Only the feet touch the floor.
  for(let j=max(0,floor((d.y-.52)*160));j<min(groundH,(d.y+.96)*160);j++){
   for(let i=max(0,floor((d.x-.79)*160));i<min(groundW,(d.x+1.1)*160);i++){
    const x=i/160,y=j/160;
    const a1=max(0,abs(x-d.x-.28)-.62),b1=max(0,abs(y-d.y-.39)-.36);
    let f=1-.13*clamp(1-(a1*a1+b1*b1)*51,0,1);
    for(const [u,v] of d.legs){
     const s=clamp(((x-u)*.4+(y-v)*.55)/.4625,0,.72);
     const q=(x-u-.4*s)**2+(y-v-.55*s)**2;
     f-=.38*clamp(1-q/(.024+s*.048)**2,0,1)/(1+12*s);
    }
    const k=j*groundW+i,p=a[k];
    a[k]=rgba((p&255)*f,((p>>8)&255)*f,((p>>16)&255)*f);
   }
  }
 }
 return a;
}
let lastGroundKey,ground,room;
class View {
 constructor(w,h){
  this.w=w;this.h=h;this.pix=new Uint32Array(w*h);this.depth=new Float32Array(w*h);
 }
 aim(eye,at,fov,up=Z){
  this.eye=eye;this.f=unit(sub(at,eye));this.r=unit(cross(this.f,up));this.u=cross(this.r,this.f);
  this.k=this.h/(2*tan(fov*DEG/2));this.cx=this.w/2;this.cy=this.h/2;
 }
 project(pt){
  const d=sub(pt,this.eye),z=dot(d,this.f);return [this.cx+this.k*dot(d,this.r)/z,this.cy-this.k*dot(d,this.u)/z,z];
 }
 drawFloor(sim){
  const [ex,ey,ez]=this.eye,[fx,fy,fz]=this.f,[rx,ry]=this.r,[ux,uy,uz]=this.u;
  const [px,py,angle]=sim.pose,c=cos(angle),s=sin(angle),W=this.w,H=this.h;
  const k=this.k,buf=this.pix,depth=this.depth;
  for(let j=0;j<H;j++){
   const b=(this.cy-j-.5)/k,z=-ez/(fz+b*uz),base=j*W;
   if(z<=near||z>60){
    const v=min(247,212+65*j/H);buf.fill(rgba(v-9,v,v+4),base,base+W);depth.fill(0,base,base+W);continue;
   }
   const dz=1/z,l=z/k,dx=l*rx,dy=l*ry;
   let x=ex+z*(fx+ux*b)+dx*(.5-this.cx),y=ey+z*(fy+uy*b)+dy*(.5-this.cx);
   for(let i=0;i<W;i++,x+=dx,y+=dy){
    const idx=base+i;
    let p=x>=0&&x<9&&y>=0&&y<5.6?ground[(x*160|0)+(y*160|0)*groundW]:0xffeae7e1;
    if(abs(x-px)<.58&&abs(y-py)<.58){
     const tx=x-px,ty=y-py,ax=c*tx+s*ty,ay=-s*tx+c*ty;
     const bx=ax-.041*c-.06*s,by=ay+.041*s-.06*c;
     const u=max(0,abs(ax-WB/2)-.16),v=max(0,abs(ay)-.075);
     const e=max(0,abs(bx-WB/2)-.165),f=max(0,abs(by)-.083);
     const wx=abs(ax-WB/2)-WB/2,wy=abs(ay)-TRACK/2;
     const shade=1-.44*max(0,1-120*(u*u+v*v))**2-.21*max(0,1-170*(e*e+f*f))-.44*max(0,1-500*(wx*wx+wy*wy))**2;
     p=rgba((p&255)*shade,((p>>8)&255)*shade,((p>>16)&255)*shade);
    }
    buf[idx]=p;depth[idx]=dz;
   }
  }
 }
 // Depth tested triangle scan conversion. Depth is reciprocal camera distance.
 fill(x0,y0,z0,x1,y1,z1,x2,y2,z2,col){
  if(y0>y1){let a=x0;x0=x1;x1=a;a=y0;y0=y1;y1=a;a=z0;z0=z1;z1=a}
  if(y1>y2){let a=x1;x1=x2;x2=a;a=y1;y1=y2;y2=a;a=z1;z1=z2;z2=a}
  if(y0>y1){let a=x0;x0=x1;x1=a;a=y0;y0=y1;y1=a;a=z0;z0=z1;z1=a}
  const w=this.w,h=this.h,first=max(0,ceil(y0-.5)),end=min(h,ceil(y2-.5));
  if(first>=end||max(x0,x1,x2)<0||min(x0,x1,x2)>w)return;
  const m=(x2-x0)/(y2-y0),m1=(x1-x0)/(y1-y0),m2=(x2-x1)/(y2-y1),
        dz=(z2-z0)/(y2-y0),slope=(z1-z0-dz*(y1-y0))/(x1-x0-m*(y1-y0));
  if(!Number.isFinite(slope))return;
  const buf=this.pix,depth=this.depth;
  for(let y=first;y<end;y++){
   const a=y+.5-y0,b=y+.5-y1,x=x0+a*m,xr=b<0?x0+a*m1:x1+b*m2;
   let l=max(0,ceil(min(x,xr)-.5)),r=min(w,ceil(max(x,xr)-.5));
   let z=z0+a*dz+(l+.5-x)*slope;
   for(let i=y*w+l,to=y*w+r;i<to;i++,z+=slope)if(z>depth[i]){depth[i]=z;buf[i]=col}
  }
 }
 clipped(v,col){
  const poly=[];
  for(let i=0;i<3;i++){
   let a=v[i],b=v[(i+1)%3];
   if(a[2]>=near)poly.push(a);
   if((a[2]>=near)!==(b[2]>=near)){
    const t=(near-a[2])/(b[2]-a[2]);poly.push([lerp(a[0],b[0],t),lerp(a[1],b[1],t),near]);
   }
  }
  for(let i=2;i<poly.length;i++){
   const [a,b,c]=[poly[0],poly[i-1],poly[i]].map(p=>[this.cx+this.k*p[0]/p[2],this.cy-this.k*p[1]/p[2],1/p[2]]);
   this.fill(...a,...b,...c,col);
  }
 }
 mesh(mesh,m=frame()){
  const [o,u,v,w]=m;
  const local=p=>[dot(p,u),dot(p,v),dot(p,w)];
  const e=local(sub(this.eye,o)),r=local(this.r),s=local(this.u),f=local(this.f),sun=local(light);
  const ox=dot(e,r),oy=dot(e,s),oz=dot(e,f),cx=this.cx,cy=this.cy,k=this.k;
  const half=unit(add(sun,local(mul(this.f,-1))));
  for(let t of mesh.tris){
   const {a,b,c,n,col,gloss}=t;
   if(dot(n,e)<=dot(n,a))continue;
   let z0=dot(f,a)-oz,z1=dot(f,b)-oz,z2=dot(f,c)-oz;
   if(max(z0,z1,z2)<near)continue;
   const x0=dot(r,a)-ox,x1=dot(r,b)-ox,x2=dot(r,c)-ox,y0=dot(s,a)-oy,y1=dot(s,b)-oy,y2=dot(s,c)-oy;
   const l=.63+.19*dot(n,[u[2],v[2],w[2]])+.33*max(0,dot(sun,n));
   const spec=gloss*150*max(0,dot(n,half))**14;
   const rgb=rgba((col>>16)*l+spec,((col>>8)&255)*l+spec,(col&255)*l+spec+(1-l)*6);
   if(min(z0,z1,z2)<near)this.clipped([[x0,y0,z0],[x1,y1,z1],[x2,y2,z2]],rgb);
   else this.fill(cx+k*x0/z0,cy-k*y0/z0,1/z0,cx+k*x1/z1,cy-k*y1/z1,1/z1,cx+k*x2/z2,cy-k*y2/z2,1/z2,rgb);
  }
 }
 stroke(a,b,color,size=1,alpha=1){
  const p=this.project(a),q=this.project(b);
  if(p[2]<near||q[2]<near)return;
  const d=min(5000,ceil(max(abs(q[0]-p[0]),abs(q[1]-p[1]))))||1;
  for(let i=0;i<=d;i++){
   const t=i/d,x=round(lerp(p[0],q[0],t)),y=round(lerp(p[1],q[1],t)),depth=lerp(1/p[2],1/q[2],t);
   if(x<size||x>=this.w-size||y<size||y>=this.h-size)continue;
   for(let v=-size;v<=size;v++)for(let u=-size;u<=size;u++){
    const k=x+u+(y+v)*this.w;if(depth<this.depth[k]*.995)continue;
    const p=this.pix[k];
    this.pix[k]=rgba(lerp(p&255,color>>16,alpha),lerp((p>>8)&255,(color>>8)&255,alpha),lerp((p>>16)&255,color&255,alpha));
   }
  }
 }
}

