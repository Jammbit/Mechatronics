'use strict';
const maxYdlidarTurn=2000;
// YDLIDAR single-channel packets, two bytes per sample. Only a complete
// turn delimited by two start packets can replace the current display.
function ydlidarDecoder(onScan,hasFlags){
 let pending=new Uint8Array(),turn=null;
 return chunk=>{
  const data=new Uint8Array(pending.length+chunk.length);
  data.set(pending);data.set(chunk,pending.length);
  const view=new DataView(data.buffer);
  const word=i=>view.getUint16(i,true);
  let i=0;
  while(i+10<=data.length){
   if(word(i)!==0x55aa){i++;continue}
   const count=data[i+3],end=i+10+2*count;
   const first=word(i+4),last=word(i+6);
   if(!count||!(first&1)||!(last&1)||first>=360*128||last>=360*128){i++;continue}
   if(end>data.length)break;
   // XOR of every word, including the stored checksum, must be zero.
   let check=0;
   for(let j=i;j<end;j+=2)check^=word(j);
   if(check){turn=null;i++;continue}
   if(data[i+2]&1){
    if(turn?.length)onScan(turn);
    turn=[];
   }
   if(turn){
    const start=(first>>1)/64,arc=((last>>1)/64-start+360)%360;
    for(let j=0;j<count;j++){
     const sample=word(i+10+2*j);
     // X4 Pro uses the low two bits for interference. Treat reflections
     // (2) and ambient light (3) as missing returns. X2 uses quarter-mm.
     const mm=hasFlags?(sample&2?0:sample>>2):sample/4;
     const correction=mm?Math.atan(21.8*(155.3-mm)/(155.3*mm))*180/Math.PI:0;
     const bearing=start+arc*j/Math.max(count-1,1)+correction;
     turn.push([(bearing+360)%360,mm]);
    }
    if(turn.length>maxYdlidarTurn)turn=null;
   }
   i=end;
  }
  pending=data.slice(i);
 };
}

// SLAMTEC standard SCAN response. Ignore startup text and any leftover
// samples until we see the complete response descriptor for this command.
function rplidarDecoder(onScan,onDescriptor=()=>{}){
 const descriptor=[0xa5,0x5a,5,0,0,0x40,0x81];
 let streaming=false,pending=new Uint8Array(),turn=null;
 return chunk=>{
  const data=new Uint8Array(pending.length+chunk.length);
  data.set(pending);data.set(chunk,pending.length);
  let i=0;
  while(!streaming&&i+descriptor.length<=data.length){
   if(!descriptor.every((byte,j)=>data[i+j]===byte)){i++;continue}
   i+=descriptor.length;
   streaming=true;
   onDescriptor();
  }
  // Five bytes per measurement. The low sync bits must be complements
  // and the low bit of the angle word is always set.
  while(streaming&&i+5<=data.length){
   const flags=data[i]&3,angleWord=data[i+1]|(data[i+2]<<8);
   if((flags!==1&&flags!==2)||!(angleWord&1)||angleWord>=360*128){
    turn=null;i++;continue;
   }
   if(flags===1){
    if(turn?.length>=2)onScan(turn);
    turn=[];
   }
   if(turn){
    const angle=(angleWord>>1)/64,mm=(data[i+3]|(data[i+4]<<8))/4;
    turn.push([angle,mm]);
    if(turn.length>8192)turn=null;
   }
   i+=5;
  }
  pending=data.slice(i);
 };
}

const x2Decoder=onScan=>ydlidarDecoder(onScan,false);
const x4ProDecoder=onScan=>ydlidarDecoder(onScan,true);
const scannerProfiles={
 X4PRO:{baudRate:128000,motorDtr:false,decode:x4ProDecoder,inRange:mm=>mm>=120&&mm<=10000,
  maxPoints:maxYdlidarTurn,ratedSamples:5000,ratedHz:12},
 X2:{baudRate:115200,motorDtr:true,decode:x2Decoder,inRange:mm=>mm>=120&&mm<8000},
 A1M8:{baudRate:115200,motorDtr:false,decode:rplidarDecoder,inRange:mm=>mm>=150&&mm<=12000}
};

// Keep the raw sweep for inspection. Learn in the same frame as the trail.
const odometry=typeof module!=='undefined'?require('../motion.js'):Motion;
const mapping=typeof module!=='undefined'?require('./scan-memory.js'):ScanMemory;
function scannerFeed(model='X4PRO'){
 const {inRange,maxPoints,ratedSamples,ratedHz}=scannerProfiles[model];
 const now=()=>performance.now()/1000;
 // The X4 Pro can deliver over 800 points per sweep at 6 Hz. Pass the
 // entire valid sweep to matching, even at the slowest rotation speed.
 const newTracker=()=>new odometry.Tracker({holdStill:true,maxPoints});
 let tracker=newTracker(),memory=new mapping.Memory(),trail=[],fixed=false;
 let scan=null,scans=0,cloud=[],front=null,est=[0,0,0],hardware=null,hardwareAt=-Infinity;
 const history=[];
 let samples=0;
 function rates(){
  // Count complete turns at receipt, independently of map redraws. Include
  // no-return and interference samples in throughput, never in the map.
  const first=history[0],elapsed=scan.time-first.time;
  if(elapsed<1)return null;
  return {hz:(scans-first.scans)/elapsed,samplesPerSecond:(samples-first.samples)/elapsed};
 }
 function saveMap(){
  return {format:'rc-lab-scan-v1',model,pose:est.slice(),learned:memory.learned};
 }
 function rebase(travel){
  // Map files store the scanner pose. The motion tracker uses the rear axle.
  const [x,y,a]=est;
  tracker=newTracker();
  tracker.pose=[x+(1-Math.cos(a))*odometry.LIDAR,y-Math.sin(a)*odometry.LIDAR,a];
  tracker.travel=travel;
 }
 function setFixed(enabled){
  if(enabled===fixed)return;
  fixed=enabled;
  // Start from fresh scan and sensor baselines when releasing the lock.
  rebase(tracker.travel);
 }
 function resetMap(saved){
  if(saved!==undefined&&(saved?.format!=='rc-lab-scan-v1'||!mapping.valid(saved.pose,3)||
     !Array.isArray(saved.learned)))throw Error('Choose an RC Lab scanner map.');
  if(saved&&saved.model!==model)throw Error('Select the scanner model used to save this map.');
  memory=new mapping.Memory(saved?.learned);
  est=saved?saved.pose.slice():[0,0,0];
  rebase(0);
  history.length=0;samples=0;
  trail=[];scan=null;scans=0;cloud=[];front=null;
 }
 function motion(sample,time=now()){
  hardware=sample;hardwareAt=time;
  if(fixed||!scan)return;
  tracker.update({time,ticks:sample.ticks,gyroZ:sample.gyroZ});
 }
 function receive(points,time=now()){
  if(scan&&(time<scan.time||time-scan.time>1))history.length=0;
  scan={time,points};
  scans++;front=null;
  samples+=points.length;
  history.push({time,scans,samples});
  while(history.length>1&&(time-history[1].time>=3||history.length>128))history.shift();
  const local=[];
  for(const [angle,mm] of points){
   if(!inRange(mm))continue;
   const d=mm/1000,a=-angle*Math.PI/180;
   local.push([d*Math.cos(a),d*Math.sin(a),d]);
   if(angle<=12||angle>=348)front=Math.min(front??Infinity,d);
  }
  if(!fixed){
   const first=scans===1&&time-hardwareAt<=.25?hardware:null;
   tracker.update({time,ticks:first?.ticks,gyroZ:first?.gyroZ},local);
  }
  const [x,y,a]=tracker.pose,c=Math.cos(a),s=Math.sin(a);
  if(!fixed)est=[x+(c-1)*odometry.LIDAR,y+s*odometry.LIDAR,a];
  cloud=local.map(([u,v,d])=>[est[0]+c*u-s*v,est[1]+s*u+c*v,d]);
  memory.observe(time,est,cloud,fixed?cloud.length>0:tracker.ready);
  const last=trail.at(-1);
  if(!last||tracker.ready&&Math.hypot(est[0]-last[0],est[1]-last[1])>.035){
   trail.push(est);if(trail.length>1200)trail.shift();
  }
 }
 function telemetry(time=now()){
  const age=scan?(time-scan.time)*1000:null;
  const current=age!==null&&age<=320?cloud:[];
  const sources=fixed&&current.length?{rotation:'fixed',travel:'fixed'}:tracker.sourcesAt(time);
  return {local:true,model,fixed,est,origin:est.slice(0,2),cellSize:mapping.resolution,scans,front:current.length?front:null,
   rates:age!==null&&age<=320?rates():null,ratedSamples,ratedHz,
   sources,travel:tracker.travel,v:sources.travel?(fixed?0:tracker.speed):undefined,yaw:sources.rotation?(fixed?0:tracker.yaw):undefined,
   ticks:sources.travel==='encoder'?tracker.encoder.ticks:undefined,hardware:time-hardwareAt<=.25?hardware:null,
   cloud:current,recent:current.length?memory.recent:[],learned:memory.learned,cleared:memory.cleared,points:[],path:[],trail,
   sampleAgeMs:age,age:0,cameraId:null};
 }
 return {receive,motion,telemetry,saveMap,resetMap,setFixed,sensors:()=>({motion:hardware,scan,cameraTime:null})};
}

async function readScanner(port,model,receive,report,signal){
 const profile=scannerProfiles[model];
 const a1=model==='A1M8',stop=Uint8Array.of(0xa5,0x25);
 let reader,writer,timer,received=false,descriptor=false;
 const cancel=()=>reader?.cancel().catch(()=>{});
 const onScan=turn=>{clearTimeout(timer);receive(turn)};
 const decode=profile.decode(onScan,()=>{descriptor=true});
 try{
  await port.open({baudRate:profile.baudRate,bufferSize:16384});
 }catch(err){
  if(err.name==='NetworkError')throw Error('Cannot open USB port · Close other readers and check serial permissions');
  throw err;
 }
 try{
  if(signal.aborted)return;
  // Both YDLIDAR models stream automatically but their adapters use
  // opposite motor signals. Only the A1M8 needs a SCAN command.
  await port.setSignals({dataTerminalReady:profile.motorDtr});
  if(a1){
   writer=port.writable.getWriter();
   await writer.write(stop);
   await new Promise(resolve=>setTimeout(resolve,500));
   if(signal.aborted)return;
   await writer.write(Uint8Array.of(0xa5,0x20)); // standard SCAN
  }
  if(signal.aborted)return;
  reader=port.readable.getReader();
  signal.addEventListener('abort',cancel);
  timer=setTimeout(()=>{
   if(!received)report('No USB data · Check the selected port, cable and scanner power');
   else if(a1&&descriptor)report('A1M8 replied but no full turn · Check that the scanner spins');
   else report('USB data received but no '+model+' scans · Check the model and port');
  },3500);
  while(!signal.aborted){
   const {value,done}=await reader.read();
   if(done)break;
   if(value.length){received=true;decode(value)}
  }
 }finally{
  clearTimeout(timer);
  signal.removeEventListener('abort',cancel);
  reader?.releaseLock();
  if(writer){
   await writer.write(stop).catch(()=>{});
   writer.releaseLock();
  }
  await port.setSignals({dataTerminalReady:!profile.motorDtr}).catch(()=>{});
  await port.close().catch(()=>{});
 }
}

function connectScanner(button,selector,report,onSweep){
 let connection;
 const feeds=new Map();
 button.hidden=selector.hidden=false;
 selector.onchange=()=>{
  if(!feeds.has(selector.value))feeds.set(selector.value,scannerFeed(selector.value));
  window.monitorFeed=feeds.get(selector.value);
  report(navigator.serial?'Select Connect and choose the '+selector.value+' USB port':
   'Open in Chromium to connect a USB scanner');
 };
 selector.onchange();
 window.addEventListener('pagehide',()=>connection?.abort());
 button.onclick=async()=>{
  button.disabled=true;
  if(connection){
   connection.abort();
   return;
  }
  selector.disabled=true;
  const model=selector.value;
  try{
   if(!navigator.serial)throw Error('Open this file in Chromium to use USB serial.');
   const port=await navigator.serial.requestPort();
   connection=new AbortController();
   report('Waiting for '+model+' scans');
   button.textContent='Disconnect';button.disabled=false;
   const feed=window.monitorFeed;
   await readScanner(port,model,turn=>{
    feed.receive(turn);
    onSweep();
   },report,connection.signal);
   report(model+' disconnected · Select Connect to try again');
  }catch(err){
   report(err.name==='NotFoundError'?'No port selected':err.message);
  }finally{
   if(connection)window.monitorFeed.resetMap(window.monitorFeed.saveMap());
   connection=null;
   button.textContent='Connect';button.disabled=selector.disabled=false;
  }
 };
}

if(typeof module!=='undefined')module.exports={x2Decoder,x4ProDecoder,rplidarDecoder,scannerFeed,readScanner};
