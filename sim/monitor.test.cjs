'use strict';
// Keep generated samples outside the car deployment.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const {build,filename}=require('./build-demo.cjs');
const {createCar,X2}=require('../car/index.js');
const {startMonitor}=require('../car/monitor.js');
const {createDemo}=require('./demo.js');

function offlineTest(){
 const page=fs.readFileSync(path.join(__dirname,filename),'utf8').replace(/\r\n/g,'\n');
 assert(page===build(),'Refresh the offline demo with node sim/build-demo.cjs');
 assert.doesNotMatch(page,/<script src=|<link rel="stylesheet"/);
 // Run the embedded controller without any Node globals or server.
 const script=page.match(/<script>([\s\S]*?)<\/script>/)[1];
 const window={};
 let step;
 vm.runInNewContext(script,{window,performance,setInterval:fn=>{step=fn}});
 for(let i=0;i<120;i++)step();
 const frame=window.monitorFeed.telemetry();
 assert(frame.label==='Demo'&&frame.travel>0&&frame.scans>1);
 assert.equal(window.monitorFeed.sensors().scan.mm.length,X2.count);
 console.log('Offline demo generated from current sources and navigating without a server.');
}

async function test(){
 offlineTest();
 const car=createCar();
 const server=await startMonitor(car,{port:0});
 try{
  const {address,port}=server.address();
  assert.equal(address,'127.0.0.1');
  const url='http://'+address+':'+port;
  const read=async()=> (await fetch(url+'/telemetry')).json();
  assert.equal(await (await fetch(url+'/live')).text(),'rc-lab-controller');
  for(const file of ['/','/motion.js','/monitor/map.js','/monitor/scan-memory.js','/monitor/serial.js','/monitor/display.js','/monitor/screen.css']){
   const response=await fetch(url+file);
   assert.equal(response.status,200);
   assert((await response.text()).length>0);
  }
  assert.equal((await fetch(url+'/observations.json')).status,404);
  assert.equal((await fetch(url+'/telemetry',{method:'POST'})).status,405);
  const empty=await read();
  assert.equal(empty.label,'');
  assert.equal(empty.sampleAgeMs,null);
  assert.equal(empty.age,null);
  assert.equal(empty.front,null);
  assert.equal(empty.cameraId,null);
  assert.equal((await fetch(url+'/camera')).status,204);
  assert.deepEqual(await (await fetch(url+'/sensors')).json(),{motion:null,scan:null,cameraTime:null});

  car.operator({action:'goal',goal:[1,0]});
  const rangeMM=new Uint16Array(X2.count).fill(3000);
  rangeMM[0]=X2.maxMM;
  const rgba=new Uint8ClampedArray(512*210*4).fill(145);
  const cmd=car.sense({time:0,ticks:0,gyroZ:0,rangeMM,rgba});
  // Drivers may recycle both input buffers as soon as sense returns.
  rgba.fill(0);rangeMM.fill(0);
  const pixels=Buffer.from(await (await fetch(url+'/camera')).arrayBuffer());
  assert.deepEqual(pixels,Buffer.alloc(512*210*4,145));
  const raw=await (await fetch(url+'/sensors')).json();
  assert.equal(raw.cameraTime,0);
  assert.deepEqual(raw.motion,{time:0,ticks:0,gyroZ:0});
  assert.deepEqual(raw.scan.mm.slice(0,3),[X2.maxMM,3000,3000]);
  const data=await read();
  assert.deepEqual(data.sources,{rotation:'gyro',travel:'encoder'});
  assert.equal(data.cloud.length,X2.count-1);
  // Wall fitting needs measured positions inside cells. Reports used by
  // the simulator and planner still refer to the original grid centres.
  const offGrid=pair=>pair.some(v=>Math.abs(v/data.cellSize-Math.round(v/data.cellSize))>.01);
  assert(data.recent.some(offGrid));
  assert.deepEqual(data.recent,car.snapshot({measured:true}).recent);
  assert(!car.snapshot().recent.some(offGrid));
  assert(data.front>2&&data.front<3);
  assert(data.sampleAgeMs>=0);
  assert.deepEqual(data.cmd,cmd);
  assert.deepEqual(data.goal,[1,0]);
  // Reading the screen neither filters the original cloud nor steals a redraw.
  assert.equal(car.report().cloud.length,X2.count);
  assert.equal(car.report().cloud,undefined);
  assert.deepEqual((await read()).recent,data.recent);
  assert.equal(car.report().cloud,undefined);

  car.sense({time:.1,ticks:0,gyroZ:0,rangeMM:rangeMM.fill(X2.maxMM)});
  const saturated=await read();
  assert.equal(saturated.front,null);
  assert.deepEqual(saturated.cloud,[]);
  car.operator({action:'start'});
  assert.equal((await read()).sampleAgeMs,null);
  assert.equal((await fetch(url+'/camera')).status,204);
  assert.equal((await (await fetch(url+'/sensors')).json()).scan,null);
  car.sense({time:0,rangeMM:rangeMM.fill(1500)});
  const first=await read();
  assert.equal(first.status,'Waiting for motion');
  assert.deepEqual(first.sources,{rotation:null,travel:null});
  assert.deepEqual(first.cmd,{speed:0,steer:0});
 }finally{
  server.close();
  server.closeAllConnections();
 }

 const replay=await startMonitor(createCar(),{port:0,label:'Replay'});
 try{
  const base='http://127.0.0.1:'+replay.address().port;
  assert.equal((await fetch(base+'/live')).status,404);
  assert.equal((await (await fetch(base+'/telemetry')).json()).label,'Replay');
 }finally{replay.close();replay.closeAllConnections()}

 const demo=createDemo();
 let navigating=false,arrived=false,restarted=false;
 for(let i=0;i<60*20;i++){
  demo.step();
  const state=demo.car.report();
  if(state.status==='Navigating'&&state.v>0)navigating=true;
  if(state.status==='Arrived')arrived=true;
  if(arrived&&state.travel===0){restarted=true;break}
 }
 assert(navigating&&arrived&&restarted);
 console.log('Monitor assets, read-only telemetry, camera, raw samples, independent map reports and demo loop passed.');
}
test().catch(err=>{console.error(err);process.exitCode=1});
