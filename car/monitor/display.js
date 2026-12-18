'use strict';
const $=id=>document.getElementById(id);
const text=(id,value)=>{$(id).textContent=value??'—'};
const pressed=(el,value)=>el.setAttribute('aria-pressed',String(value));
const feed=$('feed'),fp=feed.getContext('2d',{alpha:false}),speeds=[];
const options={follow:false,zoom:1,laser:true,route:true,trail:true};
let pilot,warning='',cameraId=null,liveCamera=false,motionOK=false,scanOK=false;
let inputMessage='',usbFrame=null,usbTimer;
if(!window.monitorFeed&&(location.protocol==='file:'||location.pathname==='/usb')){
 document.body.classList.add('local');
 connectScanner($('connect'),$('scanner'),message=>{
  inputMessage=message;requestUsbFrame();
 },requestUsbFrame);
 document.querySelector('.logo span').textContent='Scanner view';
 $('mapMenu').onclick=()=>{
  $('fixedScanner').checked=window.monitorFeed.telemetry().fixed;
  text('mapMessage','');
  $('memoryDialog').showModal();
 };
 $('fixedScanner').onchange=()=>window.monitorFeed.setFixed($('fixedScanner').checked);
 $('mapDone').onclick=()=>$('memoryDialog').close();
 $('saveMap').onclick=()=>{
  const saved=window.monitorFeed.saveMap();
  const link=document.createElement('a');
  link.href=URL.createObjectURL(new Blob([JSON.stringify(saved)],{type:'application/json'}));
  link.download='RC-Lab-'+saved.model+'-map.json';
  link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),30000);
 };
 $('loadMap').onclick=()=>$('mapFile').click();
 $('mapFile').onchange=async()=>{
  const file=$('mapFile').files[0];
  if(!file)return;
  $('mapFile').value='';
  try{
   if(file.size>2000000)throw Error('Map file is too large.');
   const saved=JSON.parse(await file.text());
   if(window.monitorFeed.saveMap().learned.length&&!confirm('Replace the current scanner map and trail?'))return;
   window.monitorFeed.resetMap(saved);
   text('mapMessage','Loaded '+file.name);
  }catch(e){text('mapMessage',e instanceof SyntaxError?'Choose a valid JSON map.':e.message)}
 };
 $('newMap').onclick=()=>{
  if(!confirm('Clear the scanner map and trail and reset the starting position?'))return;
  window.monitorFeed.resetMap();
  text('mapMessage','New map started.');
 };
 if(location.pathname==='/usb')pollMotion();
}

// Only the Pi launcher exposes this same-origin, read-only hardware feed.
async function pollMotion(){
 let delay=30;
 try{
  const res=await fetch('/motion',{signal:AbortSignal.timeout(250)});
  if(!res.ok)throw Error();
  window.monitorFeed.motion(await res.json());
 }catch{
  window.monitorFeed.motion({ticks:null,gyroZ:null,encoder:'Pi sensor service unavailable'});
  delay=500;
 }
 setTimeout(pollMotion,delay);
}

function redraw(){
 if(pilot)paintMap($('map'),pilot,options);
}
function resize(){
 const canvas=$('history');
 canvas.width=canvas.clientWidth*2;canvas.height=canvas.clientHeight*2;
 if(pilot){redraw();drawSpeed();drawSensor()}
}
function drawSpeed(){
 const canvas=$('history'),q=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
 q.clearRect(0,0,w,h);
 if(speeds.length<2)return;
 const low=min(0,...speeds),high=max(1,...speeds);
 const y=v=>4+(high-v)/(high-low)*(h-8),x=i=>w-5-(speeds.length-1-i)*w/63;
 q.strokeStyle='#455b6d';q.lineWidth=2;
 q.beginPath();q.moveTo(0,y(0));q.lineTo(w,y(0));q.stroke();
 q.beginPath();speeds.forEach((v,i)=>q.lineTo(x(i),y(v)));
 q.strokeStyle='#5ce2d2';q.lineWidth=3;q.lineJoin='round';q.stroke();
 q.lineTo(x(speeds.length-1),y(0));q.lineTo(x(0),y(0));q.closePath();
 q.fillStyle='#5ce2d233';q.fill();
 q.beginPath();q.arc(x(speeds.length-1),y(speeds.at(-1)),4,0,TAU);q.fillStyle='#5ce2d2';q.fill();
}

function setView(follow){
 options.follow=follow;
 pressed($('overview'),!follow);pressed($('follow'),follow);
 $('in').disabled=follow&&options.zoom>=4;
 $('out').disabled=follow&&options.zoom<=.25;
 redraw();
}
$('overview').onclick=()=>setView(false);
$('follow').onclick=()=>setView(true);
for(const id of ['laser','trail','route'])$(id).onclick=()=>{
 options[id]=!options[id];pressed($(id),options[id]);redraw();
};
function zoom(factor){
 options.zoom=clamp(options.zoom*factor,.25,4);
 setView(true);
}
$('in').onclick=()=>zoom(2);$('out').onclick=()=>zoom(.5);
$('map').onwheel=e=>{e.preventDefault();zoom(Math.exp(-e.deltaY*.001))};
$('preview').onclick=()=>{$('zoomed').showModal();drawSensor()};
$('back').onclick=()=>$('zoomed').close();
$('fullscreen').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.documentElement.requestFullscreen();
document.onfullscreenchange=()=>{
 const button=$('fullscreen');
 button.title=document.fullscreenElement?'Exit fullscreen':'Enter fullscreen';
 button.setAttribute('aria-label',button.title);
};

async function readData(name){
 if(window.monitorFeed)return window.monitorFeed[name]();
 const response=await fetch('/'+name,{signal:AbortSignal.timeout(800)});
 if(!response.ok)throw Error('Monitor unavailable');
 return response.json();
}

$('inspect').onclick=async()=>{
 $('packet').showModal();
 text('motionData','Reading…');text('rangeData','');text('cameraData','');
 try{
  const {motion,scan,cameraTime}=await readData('sensors');
  if(!pilot?.local)text('motionData',motion?JSON.stringify(motion,null,2)+'\nSeconds · Encoder ticks · Gyro Z in rad/s':'No motion sample');
  text('cameraData',cameraTime===null?'No fresh frame':cameraTime.toFixed(3)+' s · 512 × 210 RGBA');
  const rows=[];
  if(scan?.points){
   rows.push(scan.points.length+' readings · Degrees clockwise, range in mm'+(scanOK?'':' · Last sweep'));
   for(const [bearing,mm] of scan.points)rows.push(bearing.toFixed(2).padStart(6)+'°   '+mm);
  }else if(scan){
   rows.push(scan.time.toFixed(3)+' s · '+scan.mm.length+' readings'+(scanOK?'':' · Last sweep'));
   for(let i=0;i<scan.mm.length;i+=10)rows.push((360*i/scan.mm.length).toFixed(1).padStart(5)+'°   '+
    scan.mm.slice(i,i+10).map(n=>String(n).padStart(4)).join(' '));
  }
  text('rangeData',rows.join('\n')||'No sweep received');
 }catch{text('motionData','Sensor connection unavailable')}
};
$('close').onclick=()=>$('packet').close();

function update(r,connected){
 const waiting=r.sampleAgeMs===null,stopped=r.sampleAgeMs>320,fault=r.status==='Sensor fault';
 const fresh=connected&&!waiting&&!stopped&&!fault;
 const labels={encoder:'Encoder',gyro:'Gyro',lidar:'LiDAR',fixed:'Fixed'};
 const rotation=(fresh||r.local)&&r.sources?.rotation,travel=(fresh||r.local)&&r.sources?.travel;
 text('rotationSource',labels[rotation]);text('travelSource',labels[travel]);
 motionOK=fresh&&!r.local&&!!rotation&&!!travel;
 const age=r.age===null?null:round(1000*r.age+r.sampleAgeMs);
 scanOK=fresh&&age!==null&&age<=320;
 const status=!connected?'Disconnected':waiting?'Waiting for data':fault?r.status:
  stopped?'Input stopped':!scanOK?'LiDAR timeout':r.local?r.model+' connected':r.status;
 text('status',status);
 $('status').parentElement.dataset.tone=!connected||fault||stopped?'error':
  !scanOK||(!r.local&&!['Navigating','Arrived','Manual','Ready'].includes(status))?'warn':'ok';
 $('source').hidden=!r.label;text('source',r.label);
 warning=!connected?'Reconnecting…':waiting?'Waiting for samples':
  !motionOK?'Last known position':!scanOK?'No fresh LiDAR scan':'';
 text('driveMode',!motionOK?'Standby':r.manual?'Manual':r.goal?'Autopilot':'Idle');
 if(r.local){
  text('driveMode',r.fixed?'Fixed':'USB');
  text('savedLabel','Permanent · '+r.learned.length);
  text('mapStats',r.learned.length+' permanent cells · '+r.recent.length+' provisional · '+r.cleared+' cleared');
  $('saveMap').disabled=!r.learned.length;
  text('returns',scanOK?r.cloud.length:null);
  const hz=r.rates?.hz.toFixed(1),rate=r.rates&&round(r.rates.samplesPerSecond);
  text('scanHz',hz);
  text('sampleRate',rate);
  text('usbAge',scanOK?age:null);
  text('usbSpeed',travel?r.v?.toFixed(2):null);
  warning=waiting?inputMessage:stopped?'No fresh scan · Check the '+r.model+' connection':!r.cloud.length?'No valid returns':'';
  if(!warning&&(!rotation||!travel))warning=r.scans<2?'Waiting for a second sweep':'Map paused · Need more fixed features';
  if($('packet').open){
   text('lidarRates',[
    r.rates?rate+' samples/s · '+hz+' sweeps/s':scanOK?'Measuring…':'No fresh scan',
    r.ratedSamples?'Rated up to '+r.ratedSamples+' samples/s · '+r.ratedHz+' Hz':'',
    scanOK?r.cloud.length+' valid returns in the latest sweep':'',
    'Sample rate includes zero and filtered readings.'
   ].filter(Boolean).join('\n'));
   const h=r.hardware;
   text('motionData',[
    'Rotation   '+(labels[rotation]||'Waiting'),
    'Travel     '+(labels[travel]||'Waiting'),
    h?'AS5600     '+h.encoder:'Open Start Car Monitor for Pi sensors',
    h?'Gyro       '+(h.gyro||'Unavailable'):'',
    h?.ticks!=null?'Ticks      '+h.ticks:'',
    (r.yaw??h?.gyroZ)!=null?'Turn rate  '+((r.yaw??h.gyroZ)/DEG).toFixed(1)+' °/s':''
   ].filter(Boolean).join('\n'));
  }
 }
 text('speed',motionOK?r.v.toFixed(2):null);
 text('front',scanOK?r.front?.toFixed(2):null);
 text('age',scanOK?age+' ms':'No scan');
 text('goal',motionOK&&r.goal?hypot(r.est[0]-r.goal[0],r.est[1]-r.goal[1]).toFixed(2):null);
 text('heading',rotation&&fresh?round(r.est[2]/DEG)+'°':null);
 text('gyro',rotation?(r.yaw/DEG).toFixed(1):null);
 text('travel',travel?r.travel.toFixed(2):null);
 text('encoder',travel==='encoder'?r.ticks:null);
 text('fixes',r.corrections+' LiDAR fixes');text('plans',r.plans+(r.plans===1?' plan':' plans'));
 text('scaninfo',scanOK?(r.model||'X2')+' · '+r.scans+' scans':'No scan');
 text('coords',fresh&&rotation&&travel?'x '+r.est[0].toFixed(2)+'  y '+r.est[1].toFixed(2)+' m':'');
 text('known',r.learned.length+(r.savedOK?' saved':' in memory'));
 text('counts',r.recent.length+' provisional · '+r.cleared+' cleared');
 const angle=motionOK?round(r.cmd.steer/DEG):null;
 text('steer',motionOK?abs(angle)+'°'+(angle>0?' L':angle<0?' R':''):null);
 $('marker').hidden=!motionOK;
 if(!motionOK||r.travel<pilot?.travel)speeds.length=0;
 if(motionOK){
  $('marker').style.left=clamp(50-100*r.cmd.steer,0,100)+'%';
  speeds.push(r.v);if(speeds.length>64)speeds.shift();
 }
 pilot=scanOK?r:{...r,age:Infinity,cloud:[],path:[]};
 $('notice').hidden=!warning;text('notice',warning);
 drawSpeed();redraw();
}

async function onboard(){
 const id=pilot.sampleAgeMs!==null&&pilot.sampleAgeMs<=320?pilot.cameraId:null;
 if(id!==null&&id!==cameraId){
  try{
   const response=await fetch('/camera',{signal:AbortSignal.timeout(400)});
   if(response.status===200){
    const pixels=new Uint8ClampedArray(await response.arrayBuffer());
    fp.putImageData(new ImageData(pixels,512,210),0,0);
    cameraId=id;
   }
  }catch{ /* Show the LiDAR sweep if a camera frame is unavailable. */ }
 }
 liveCamera=id!==null&&cameraId===id;
 if(!liveCamera)cameraId=null;
}
function drawSensor(){
 if(!pilot)return;
 const title=liveCamera?'Front camera':'LiDAR sweep';
 text('feedTitle',title);
 text('feedSource',liveCamera?'Enlarge ↗':scanOK?'1 m rings ↗':'No scan');
 feed.hidden=!liveCamera;$('sweep').hidden=liveCamera;
 if(!liveCamera)paintSweep($('sweep'),pilot);
 if(!$('zoomed').open)return;
 const detail=$('detail');
 text('detailTitle',liveCamera?title:scanOK?'LiDAR sweep · 1 m rings · Forward up':'No fresh sweep');
 if(!liveCamera)paintSweep(detail,pilot,true);
 else{
  const {q,w,h}=surface(detail);
  const ratio=min(w/feed.width,h/feed.height),width=feed.width*ratio,height=feed.height*ratio;
  q.drawImage(feed,(w-width)/2,(h-height)/2,width,height);
 }
}

// USB data is already local. Process every sweep in the reader and paint
// the latest result on the next frame, coalescing backlogged USB chunks.
// A timer keeps status and timeouts working when no new scans arrive.
function requestUsbFrame(){
 if(usbFrame!==null)return;
 clearTimeout(usbTimer);
 usbFrame=requestAnimationFrame(()=>{
  usbFrame=null;
  const r=window.monitorFeed.telemetry();
  update(r,true);
  drawSensor();
  usbTimer=setTimeout(requestUsbFrame,scanOK?Math.max(1,321-r.sampleAgeMs):250);
 });
}

async function poll(){
 let next=null;
 try{
  next=await readData('telemetry');
 }catch{ /* Retry if the local process restarts. */ }
 if(next||pilot){
  update(next||pilot,!!next);
  await onboard();
  drawSensor();
 }else text('status','Disconnected');
 setTimeout(poll,next?110:800);
}
window.addEventListener('resize',resize);
resize();
if(!document.body.classList.contains('local'))poll();
