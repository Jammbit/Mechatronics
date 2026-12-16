'use strict';
// Portable Node entry point. The caller owns sensor acquisition, the clock,
// actuator I/O and the choice of map file. No file is opened by default.
const {Brain}=require('./controller.js');
const X2=require('./x2.js');

function createCar({mapFile:storeFile=null}={}){
 const fs=storeFile?require('node:fs'):null;
 let receivedAt=null;
 const observers=new Set();
 let queuedSave=null,saving=null,canSave=true;
 let map=[];
 try{
   const r=storeFile?JSON.parse(fs.readFileSync(storeFile,'utf8')):{};
   if((r.version===1||r.version===2)&&Array.isArray(r.cells))map=r.cells;
 }catch(e){if(e.code!=='ENOENT')canSave=false}
 const brain=new Brain(map);
 let previous=JSON.stringify(map);

 // Only the latest queued snapshot is needed. Publish by atomic rename.
 async function writeMaps(){
  const tmp=storeFile+'.'+process.pid+'.tmp';
  try{
    while(queuedSave!==null){
      const snapshot=queuedSave;queuedSave=null;
      await fs.promises.writeFile(tmp,'{"version":2,"cells":'+snapshot+'}');
      await fs.promises.rename(tmp,storeFile);
    }
  }catch{
    canSave=false;queuedSave=null;
    await fs.promises.unlink(tmp).catch(()=>{});
  }finally{saving=null}
 }
 function persist(){
  if(!canSave||!storeFile)return;
  const s=JSON.stringify(brain.saved());
  if(previous===s)return;
  previous=s;queuedSave=s;
  if(!saving)saving=writeMaps();
 }

 return {
  operator(event){
   brain.operator(event);
   if(event.action==='forget'||event.action==='start'){
    receivedAt=null;persist();
    for(const observer of observers)observer(null);
   }
  },
  sense(sample){
   receivedAt=performance.now();
   const scans=brain.scans;
   const cmd=brain.sense(sample);
   if(brain.scans!==scans)persist();
   for(const observer of observers)observer(brain.fault?null:sample);
   return cmd;
  },
  // A monitor may copy fresh inputs before the driver reuses its buffers.
  // No camera frames or raw sweeps are retained by the controller.
  onSample(observer){observers.add(observer);return ()=>observers.delete(observer)},
  // Keep the steering correction consistent with a rejected actuator command.
  brake(){return brain.command={speed:0,steer:0}},
  report(full=false){return {...brain.report(full),savedOK:canSave}},
  // Wall time also advances when the sensor callback stops completely.
  snapshot({measured=false}={}){return {...brain.snapshot(true,measured),savedOK:canSave,
   sampleAgeMs:receivedAt===null?null:performance.now()-receivedAt}},
  saved(){return brain.saved()},
  async flush(){if(saving)await saving;return canSave}
 };
}

module.exports={createCar,X2};
