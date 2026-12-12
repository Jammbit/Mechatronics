'use strict';
// Run from any directory with Node 18+. Truth is used here only for scoring.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const load=names=>names.split(' ').map(n=>fs.readFileSync(path.join(__dirname,n+'.js'),'utf8')).join('\n');
const {Rig,deskAt,deskCourse,beam,rawRange}=vm.runInNewContext(
 load('x2 plant physics')+'\n;({Rig,deskAt,deskCourse,beam,rawRange})',{Uint16Array});
const {Brain,key}=vm.runInNewContext(load('x2 controller planner fusion')+'\n;({Brain,key})',{Uint16Array,Uint8ClampedArray});
const X2=require('./x2.js');
const close=(a,b,epsilon)=>assert(Math.abs(a-b)<epsilon,a+' vs '+b);
const stop={speed:0,steer:0};
{
 assert.equal(X2.hz,6);assert.equal(X2.count,500);assert.equal(X2.samplesPerSecond,3000);
 close(X2.step*180/Math.PI,-.72,1e-10);
 assert.equal(rawRange(.119,0),0);assert.equal(rawRange(.12,0),140);
 assert.equal(rawRange(1,0),1020);assert.equal(rawRange(2,0),2070);
 assert.equal(rawRange(6,0),6210);assert.equal(rawRange(8,0),8000);assert.equal(rawRange(8.001,0),0);
 const r=new Rig();
 r.pose=[1,2,0];const start=r.sample(()=>1);
 assert.equal(start.rangeMM.byteLength,1000);assert(start.rangeMM[125]<start.rangeMM[375]);
 let beams=0,images=0;
 for(let i=1;i<=60;i++){
  r.tick(stop);const sample=r.sample(()=>1);
  assert.equal(!!sample.rangeMM,i%10===0);
  beams+=sample.rangeMM?.length||0;images+=+!!sample.rgba;
 }
 assert.equal(beams,3000);assert.equal(images,7);
 r.lidarOn=false;r.tick(stop);r.sample();r.lidarOn=true;
 for(let i=2;i<=20;i++){
  r.tick(stop);assert.equal(!!r.sample().rangeMM,i===20,'Partial scan after reconnection');
 }
 const moving=new Rig({play:0,disturbance:0});
 moving.wheelSpeed=.6;
 const a=moving.sample();let z;
 for(let i=0;i<10;i++){moving.tick({speed:.6,steer:0});z=moving.sample()}
 // The beginning of the sweep still sees the start distance. Its rear-facing
 // beam, acquired halfway through, should measure about 5 cm of travel.
 close(z.rangeMM[0]-a.rangeMM[0],0,6);
 close(z.rangeMM[250]-a.rangeMM[250],52,6);
 const invalid=new Brain();invalid.sense({...a,rangeMM:new Uint16Array(360)});
 assert.equal(invalid.status,'Sensor fault');
 const bad=new Brain();bad.sense({...a,desks:[]});assert.equal(bad.status,'Sensor fault');
 console.log('X2 range limits, clockwise order, rolling sweep, independent camera and sensor schema passed.');
}
{
 // A real gap between adjacent directions must remain a gap even when it
 // would be convenient for the car to see a distant leg.
 const trace=(d,angle)=>{
  const x=.45,y=4.56,leg=[x+d*Math.cos(X2.step/2),y+d*Math.sin(X2.step/2),.01];
  return beam(x,y,Math.cos(angle),Math.sin(angle),[],[{legs:[leg]}]);
 };
 for(const a of [0,X2.step]){
  assert(trace(2.4,a)>4);assert(trace(1.25,a)<1.26);
 }
 const r=new Rig();r.desks=[deskAt(4.2,2.6)];
 assert.equal(r.contact([4.06,2.6,0]),false,'A tabletop must not fill the space under it');
 assert.equal(r.contact([3.64,2.3,0]),true);
 console.log('20 mm post falls between rays at 2.40 m and intercepts both at 1.25 m. Open underside verified.');
}
{
 // One isolated hit must survive rays through the same grid cell. A missing
 // beam, foreground occluder or saturated return cannot contradict the hit.
 const b=new Brain(),r=new Uint16Array(500).fill(3105),k=key(2.188,0);
 let t=0;
 const scan=mm=>{r[0]=mm;b.observe(r,t);t+=1/6};
 scan(2070);
 assert(b.grid[k]&&b.cells.get(k)?.point);
 for(const mm of [0,0,0,0,0,8000,8000,600,600,600,600,600])scan(mm);
 assert.equal(b.cells.get(k)?.miss,0);
 for(let i=0;i<4;i++){scan(3105);assert(b.cells.has(k))}
 // At two metres a ray gap exceeds 25 mm. Require more evidence.
 for(let i=0;i<7;i++)scan(3105);
 assert(!b.cells.has(k));
 const saved=new Brain([[k,2.188,0],key(-1,0)]);
 const restored=new Brain(JSON.parse(JSON.stringify(saved.saved())));
 assert(restored.cells.get(k).point);
 assert.equal(restored.saved().length,2);
 console.log('Single-hit blocking, sparse misses, occlusion, removal and mixed-format map reload passed.');
}
const sweep=process.argv.includes('--sweep');
const layouts=[
 deskCourse().flatMap(d=>[d.x,d.y]),
 [2.15,3.87],[2.55,4.1],[4.11,2.68],[4.28,1.85],[6.4,2.29],[6.52,2.86],
 [6.56,3.08],[4.45,2.54],[2.2,4.34],[2.55,4.5],[6.85,2.55],
 [4.11,2.68,6.56,3.08],[2.32,4.23,4.15,2.53,6.55,3.1]
];
const configs=[[6,1,42],[10,1.5,76],[6,1,11],[0,0,45]];
let passed=0,observed=0,retained=0,tight=0,smallest=Infinity,sampleMap;
function run(coords,play,disturbance,seed,memory=[],diameter=.020){
 const situation=JSON.stringify({coords,play,disturbance,seed,diameter,warm:memory.length>0});
 const r=new Rig({play,disturbance,seed}),b=new Brain(memory);
 for(let i=0;i<coords.length;i+=2)assert(r.toggleDesk(coords[i],coords[i+1],diameter));
 const legs=r.desks.flatMap(d=>d.legs),seen=new Set();
 b.operator({action:'goal',goal:[7,0]});
 for(let i=0;i<2600;i++){
  if(seed===11&&[90,410,670].includes(i))r.triggerSlip();
  const s=r.sample(),cmd=b.sense(s);
  if(s.rangeMM){
   const points=b.report(true).points;
   for(const l of legs)if(points.some(([x,y])=>Math.hypot(1+x-l[0],2.8+y-l[1])<.09))seen.add(l);
  }
  r.tick(cmd);assert.equal(r.contacts,0,situation);
  for(const [x,y,radius] of legs)for(const a of [0,.09,.18,.27]){
   const p=r.pose;
   const clear=Math.hypot(p[0]+a*Math.cos(p[2])-x,p[1]+a*Math.sin(p[2])-y)-.15-radius;
   smallest=Math.min(smallest,clear);
  }
  if(b.status==='Arrived'&&!r.speed)break;
 }
 assert.equal(b.status,'Arrived',situation);assert.equal(r.speed,0);
 assert(Math.hypot(r.pose[0]-8,r.pose[1]-2.8)<.22,situation);
 assert.equal(seen.size,legs.length,'Missing narrow cluster '+situation);
 const map=b.saved(),reopened=new Brain(JSON.parse(JSON.stringify(map)));
 const stored=reopened.report(true).learned;
 for(const [x,y] of legs)assert(stored.some(([u,v])=>Math.hypot(u+1-x,v+2.8-y)<.10),'Missing saved point '+situation);
 observed+=seen.size;retained+=legs.length;passed++;tight+=+b.grid.tight;
 return map;
}
for(const coords of sweep?layouts:[layouts[0],layouts[6]]){
 for(const config of sweep?configs:configs.slice(0,1)){
  const map=run(coords,...config);
  if(!sampleMap)sampleMap=map;
 }
}
if(sweep)for(const diameter of [.010,.015,.025,.030,.040])
 for(const config of configs)run(layouts[0],...config,[],diameter);
console.log(passed+' desk routes with zero contacts. '+observed+' narrow leg detections, '+retained+' retained across reloads. '+tight+' used the tighter clearance check.');
console.log('Minimum simulated body clearance to a desk leg '+(smallest*100).toFixed(1)+' cm.');
run(layouts[0],...configs[0],sampleMap);
console.log('Repeated the two-desk course from a saved map.');
const after=run([], ...configs[0],sampleMap);
const remaining=new Brain(after).report(true).learned;
for(const d of deskCourse())for(const [x,y] of d.legs)
 assert(!remaining.some(([u,v])=>Math.hypot(u+1-x,v+2.8-y)<.10),'Phantom leg after removal');
console.log('Revisited the old locations and cleared the removed desks.');

