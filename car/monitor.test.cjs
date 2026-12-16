'use strict';
// Runs with just car/ and Node, including the preview and the HTTP transport.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const {build,filename}=require('./build-demo.cjs');
const {createCar,X2}=require('./index.js');
const {startMonitor,desktopSession}=require('./monitor.js');
const {createDemo}=require('./monitor/demo.js');

function offlineTest(){
 const page=fs.readFileSync(path.join(__dirname,filename),'utf8').replace(/\r\n/g,'\n');
 assert(page===build(),'Refresh the offline demo with node car/build-demo.cjs');
 assert.doesNotMatch(page,/<script src=|<link rel="stylesheet"/);
 // Run the embedded controller without any Node globals or server.
 const script=page.match(/<script>([\s\S]*?)<\/script>/)[1];
 const window={};
 let step;
 vm.runInNewContext(script,{window,performance,setInterval:fn=>{step=fn}});
 for(let i=0;i<120;i++)step();
 const frame=window.offlineDemo.telemetry();
 assert(frame.demo&&frame.travel>0&&frame.scans>1);
 assert.equal(window.offlineDemo.sensors().scan.mm.length,X2.count);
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
  // Double-clicking while a driver is running must reuse its monitor.
  await desktopSession(port,async address=>{
   assert.equal(address,url);
   assert.equal((await read()).demo,false);
  });
  for(const file of ['/','/map.js','/display.js','/screen.css']){
   const response=await fetch(url+file);
   assert.equal(response.status,200);
   assert((await response.text()).length>0);
  }
  assert.equal((await fetch(url+'/observations.json')).status,404);
  assert.equal((await fetch(url+'/telemetry',{method:'POST'})).status,405);
  const empty=await read();
  assert.equal(empty.demo,false);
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
 }finally{
  server.close();
  server.closeAllConnections();
 }

 // Closing the kiosk or a failed launch must release the demo's port.
 let demoUrl;
 await desktopSession(0,async address=>{
  demoUrl=address;
  assert.equal((await (await fetch(address+'/telemetry')).json()).demo,true);
 });
 const port=Number(new URL(demoUrl).port);
 await assert.rejects(desktopSession(port,async()=>{throw Error('browser failed')}),/browser failed/);
 const check=await startMonitor(createCar(),{port});
 check.close();
 console.log('Desktop demo, existing monitor reuse and kiosk cleanup passed.');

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
