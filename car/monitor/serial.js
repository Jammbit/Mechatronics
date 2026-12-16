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

// Direct USB display uses scanner-relative coordinates. Never infer vehicle
// motion or accumulate a world map from range samples alone.
function scannerFeed(){
 let scan=null,scans=0,cloud=[],front=null;
 function receive(points){
  scan={time:performance.now()/1000,points};
  scans++;cloud=[];front=null;
  for(const [angle,mm] of points){
   if(mm<120||mm>=8000)continue;
   const d=mm/1000,a=-angle*Math.PI/180;
   cloud.push([d*Math.cos(a),d*Math.sin(a),d]);
   if(angle<=12||angle>=348)front=Math.min(front??Infinity,d);
  }
 }
 function telemetry(){
  const age=scan?performance.now()-1000*scan.time:null;
  const current=age!==null&&age<=320?cloud:[];
  return {local:true,est:[0,0,0],origin:[0,0],cellSize:.1,scans,front,
   cloud:current,recent:current,learned:[],points:[],path:[],trail:[],
   sampleAgeMs:age,age:0,cameraId:null};
 }
 return {receive,telemetry,sensors:()=>({motion:null,scan,cameraTime:null})};
}

function connectScanner(button,report){
 let reader,closing=false;
 button.hidden=false;
 button.onclick=async()=>{
  button.disabled=true;
  if(reader){
   closing=true;
   await reader.cancel().catch(()=>{});
   return;
  }
  let port,opened=false;
  try{
   if(!navigator.serial)throw Error('Open this file in Chromium to use USB serial.');
   port=await navigator.serial.requestPort();
   await port.open({baudRate:115200});
   opened=true;
   await port.setSignals({dataTerminalReady:true});
   reader=port.readable.getReader();
   const feed=scannerFeed(),decode=x2Decoder(feed.receive);
   window.monitorFeed=feed;
   report('Waiting for X2 scans');
   button.textContent='Disconnect X2';button.disabled=false;
   while(!closing){
    const {value,done}=await reader.read();
    if(done)break;
    decode(value);
   }
   report(closing?'Select the X2 USB port to begin':'X2 disconnected');
  }catch(err){
   report(err.name==='NotFoundError'?'No port selected':err.message);
  }finally{
   if(reader)reader.releaseLock();
   if(opened){
    await port.setSignals({dataTerminalReady:false}).catch(()=>{});
    await port.close().catch(()=>{});
   }
   window.monitorFeed=scannerFeed();
   reader=null;closing=false;
   button.textContent='Connect X2';button.disabled=false;
  }
 };
}

if(typeof module!=='undefined')module.exports={x2Decoder,scannerFeed};
