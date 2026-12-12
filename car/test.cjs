'use strict';
// Public interface checks. Run with only this folder and Node installed.
const assert=require('node:assert/strict');
const fs=require('node:fs'),os=require('node:os'),path=require('node:path');
const {createCar,X2}=require('./index.js');
const stopped={speed:0,steer:0};
const motion=i=>({time:i/60,ticks:0,gyroZ:0});
const scan=()=>new Uint16Array(X2.count).fill(3000);

async function test(){
 const car=createCar();
 car.operator({action:'goal',goal:[1,0]});
 let drove=false;
 for(let i=0;i<20;i++){
  const s=motion(i);
  if(i===0)s.rangeMM=scan();
  if(car.sense(s).speed>0)drove=true;
 }
 assert(drove);
 assert.deepEqual(car.sense(motion(20)),stopped);
 assert.equal(car.report().status,'LiDAR timeout');
 assert.deepEqual(car.sense({...motion(21),rangeMM:scan(),pose:[0,0,0]}),stopped);
 assert.equal(car.report().status,'Sensor fault');
 car.operator({action:'start'});
 assert.deepEqual(car.sense({...motion(0),rangeMM:new Uint16Array(10)}),stopped);
 assert.equal(car.report().status,'Sensor fault');
 const dir=fs.mkdtempSync(path.join(os.tmpdir(),'car-map-'));
 try{
  const mapFile=path.join(dir,'observations.json');
  fs.writeFileSync(mapFile,JSON.stringify({version:1,cells:[123]}));
  const a=createCar({mapFile});
  assert.deepEqual(a.saved(),[123]);
  a.operator({action:'forget'});
  assert(await a.flush());
  assert.deepEqual(createCar({mapFile}).saved(),[]);
  assert.equal(JSON.parse(fs.readFileSync(mapFile,'utf8')).version,2);
  // Different file paths prevent virtual observations from entering the car map.
  assert.deepEqual(createCar().saved(),[]);
 }finally{fs.rmSync(dir,{recursive:true,force:true})}
 console.log('Standalone control, LiDAR timeout, input validation and map reload passed.');
}
test().catch(e=>{console.error(e);process.exitCode=1});
