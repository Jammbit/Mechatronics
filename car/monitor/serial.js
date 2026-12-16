'use strict';
// YDLIDAR X2 single-channel packets, two bytes per sample. Only a complete
// turn delimited by two start packets can replace the current display.
function x2Decoder(onScan){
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
     const mm=word(i+10+2*j)/4;
     const correction=mm?Math.atan(21.8*(155.3-mm)/(155.3*mm))*180/Math.PI:0;
     const bearing=start+arc*j/Math.max(count-1,1)+correction;
     turn.push([(bearing+360)%360,mm]);
    }
    if(turn.length>2000)turn=null;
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

// Keep the raw sweep for inspection. Project just that sweep and a bounded
// trail into the launch frame, without sending any vehicle commands.
const odometry=typeof module!=='undefined'?require('../motion.js'):Motion;
function scannerFeed(model='X2'){
 const inRange=model==='A1M8'?mm=>mm>=150&&mm<=12000:mm=>mm>=120&&mm<8000;
 const tracker=new odometry.Tracker(),trail=[],now=()=>performance.now()/1000;
 let scan=null,scans=0,cloud=[],front=null,est=[0,0,0],hardware=null;
 function motion(sample,time=now()){
  hardware=sample;
  tracker.update({time,ticks:sample.ticks,gyroZ:sample.gyroZ});
 }
 function receive(points,time=now()){
  scan={time,points};
  scans++;front=null;
  const local=[];
  for(const [angle,mm] of points){
   if(!inRange(mm))continue;
   const d=mm/1000,a=-angle*Math.PI/180;
   local.push([d*Math.cos(a),d*Math.sin(a),d]);
   if(angle<=12||angle>=348)front=Math.min(front??Infinity,d);
  }
  tracker.update({time},local);
  const [x,y,a]=tracker.pose,c=Math.cos(a),s=Math.sin(a);
  est=[x+(c-1)*odometry.LIDAR,y+s*odometry.LIDAR,a];
  cloud=local.map(([u,v,d])=>[est[0]+c*u-s*v,est[1]+s*u+c*v,d]);
  const last=trail.at(-1);
  if(!last||tracker.ready&&Math.hypot(est[0]-last[0],est[1]-last[1])>.035){
   trail.push(est);if(trail.length>1200)trail.shift();
  }
 }
 function telemetry(time=now()){
  const age=scan?(time-scan.time)*1000:null;
  const current=age!==null&&age<=320?cloud:[];
  const sources=tracker.sourcesAt(time);
  return {local:true,model,est,origin:est.slice(0,2),cellSize:.1,scans,front:current.length?front:null,
   sources,travel:tracker.travel,v:sources.travel?tracker.speed:undefined,yaw:sources.rotation?tracker.yaw:undefined,
   ticks:sources.travel==='encoder'?tracker.encoder.ticks:undefined,hardware,
   cloud:current,recent:current,learned:[],points:[],path:[],trail,
   sampleAgeMs:age,age:0,cameraId:null};
 }
 return {receive,motion,telemetry,sensors:()=>({motion:hardware,scan,cameraTime:null})};
}

async function readScanner(port,model,receive,report,signal){
 const a1=model==='A1M8',stop=Uint8Array.of(0xa5,0x25);
 let reader,writer,timer,received=false,descriptor=false;
 const cancel=()=>reader?.cancel().catch(()=>{});
 const onScan=turn=>{clearTimeout(timer);receive(turn)};
 const decode=a1?rplidarDecoder(onScan,()=>{descriptor=true}):x2Decoder(onScan);
 try{
  await port.open({baudRate:115200,bufferSize:16384});
 }catch(err){
  if(err.name==='NetworkError')throw Error('Cannot open USB port · Close other readers and check serial permissions');
  throw err;
 }
 try{
  if(signal.aborted)return;
  // The A1 USB adapter starts its motor with DTR low. X2 uses DTR high
  // and streams on its own, so never send RPLIDAR commands to an X2.
  await port.setSignals({dataTerminalReady:!a1});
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
  await port.setSignals({dataTerminalReady:a1}).catch(()=>{});
  await port.close().catch(()=>{});
 }
}

function connectScanner(button,selector,report){
 let connection;
 button.hidden=selector.hidden=false;
 selector.onchange=()=>{
  window.monitorFeed=scannerFeed(selector.value);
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
   await readScanner(port,model,window.monitorFeed.receive,report,connection.signal);
   report(model+' disconnected · Select Connect to try again');
  }catch(err){
   report(err.name==='NotFoundError'?'No port selected':err.message);
  }finally{
   window.monitorFeed=scannerFeed(model);
   connection=null;
   button.textContent='Connect';button.disabled=selector.disabled=false;
  }
 };
}

if(typeof module!=='undefined')module.exports={x2Decoder,rplidarDecoder,scannerFeed,readScanner};
