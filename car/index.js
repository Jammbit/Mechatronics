'use strict';
// Portable Node entry point. The caller owns sensor acquisition, the clock,
// actuator I/O and the choice of map file. No file is opened by default.
const fs=require('node:fs');
const {Brain}=require('./controller.js');
const X2=require('./x2.js');

function createCar({mapFile:storeFile=null}={}){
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
   if(event.action==='forget'||event.action==='start')persist();
  },
  sense(sample){
   const scans=brain.scans;
   const cmd=brain.sense(sample);
   if(brain.scans!==scans)persist();
   return cmd;
  },
  // Keep the steering correction consistent with a rejected actuator command.
  brake(){return brain.command={speed:0,steer:0}},
  report(full=false){return {...brain.report(full),savedOK:canSave}},
  saved(){return brain.saved()},
  async flush(){if(saving)await saving;return canSave}
 };
}

module.exports={createCar,X2};
