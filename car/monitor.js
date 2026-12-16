'use strict';
// Optional, local, read-only display. Requiring the controller starts no server.
const fs=require('node:fs');
const path=require('node:path');
const http=require('node:http');
const {once}=require('node:events');
const {homedir}=require('node:os');
const {spawn,spawnSync}=require('node:child_process');
const {createInterface}=require('node:readline');
const {createCar,X2}=require('./index.js');
const {ranges}=require('./fusion.js');
const {RES}=require('./geometry.js');

async function openKiosk(url,unref=false){
 // A normal Chromium window already open on the Pi can absorb the kiosk launch.
 const profile=path.join(homedir(),'.config','rc-lab-monitor');
 const args=['--kiosk','--no-first-run','--no-default-browser-check','--disable-background-mode',
  '--user-data-dir='+profile,url];
 for(const command of ['chromium','chromium-browser']){
  const browser=spawn(command,args,{stdio:'ignore'});
  if(unref)browser.unref();
  try{
   const [code]=await once(browser,'exit');
   if(code)throw Error('Chromium exited with code '+code);
   return;
  }catch(err){
   if(err.code!=='ENOENT')throw err;
  }
 }
 throw Error('Install Chromium on the Pi to open the monitor.');
}

async function startMonitor(car,{port=8080,kiosk=false,demo=false}={}){
 const read=name=>fs.readFileSync(path.join(__dirname,'monitor',name));
 const files=new Map([
  ['/', ['text/html',read('index.html')]],
  ['/screen.css', ['text/css',read('screen.css')]],
  ['/map.js',['text/javascript',read('map.js')]],
  ['/display.js',['text/javascript',read('display.js')]]
 ]);
 let camera=null,sequence=0,scan=null,motion=null;
 const server=http.createServer((req,res)=>{
  res.setHeader('Cache-Control','no-store');
  res.setHeader('Content-Security-Policy',"default-src 'self'; frame-ancestors 'none'");
  res.setHeader('Cross-Origin-Resource-Policy','same-origin');
  if(!/^(127\.0\.0\.1|localhost)(:\d+)?$/.test(req.headers.host))return res.writeHead(403).end();
  if(req.method!=='GET')return res.writeHead(405,{Allow:'GET'}).end();
  if(req.url==='/favicon.ico')return res.writeHead(204).end();
  const fresh=camera&&performance.now()-camera.at<500;
  if(req.url==='/camera'){
   if(!fresh)return res.writeHead(204).end();
   res.writeHead(200,{'Content-Type':'application/octet-stream'});
   return res.end(camera.bytes);
  }
  if(req.url==='/sensors'){
   res.writeHead(200,{'Content-Type':'application/json'});
   return res.end(JSON.stringify({motion,scan,cameraTime:fresh?camera.time:null}));
  }
  if(req.url==='/telemetry'){
   const frame=car.snapshot({measured:true});
   // Saturated ranges are in the cloud for geometry, but are not obstacle hits.
   const saturation=ranges[X2.maxMM];
   frame.cloud=frame.cloud.filter(p=>p[2]<saturation);
   if(frame.front>=saturation)frame.front=null;
   res.writeHead(200,{'Content-Type':'application/json'});
   return res.end(JSON.stringify({...frame,demo,cellSize:RES,cameraId:fresh?sequence:null}));
  }
  const file=files.get(req.url);
  if(!file)return res.writeHead(404).end();
  res.writeHead(200,{'Content-Type':file[0]+'; charset=utf-8'});
  res.end(file[1]);
 });
 server.listen(port,'127.0.0.1');
 await once(server,'listening');
 const unsubscribe=car.onSample(sample=>{
  if(!sample){motion=scan=camera=null;return}
  const {time,ticks,gyroZ,rangeMM,rgba}=sample;
  motion={time,ticks,gyroZ};
  if(rangeMM)scan={time,mm:Array.from(rangeMM)};
  if(rgba){
   camera={time,at:performance.now(),bytes:Buffer.from(rgba)};
   sequence++;
  }
 });
 server.once('close',unsubscribe);
 const url='http://127.0.0.1:'+server.address().port;
 if(kiosk)openKiosk(url,true).catch(err=>console.error(err.message,'Open',url,'on the Pi desktop.'));
 return server;
}

// The desktop launcher owns only the demo it starts. A live driver or an
// existing replay on the same port must keep running when the window closes.
async function desktopSession(port=8080,open=openKiosk){
 const demo=require('./monitor/demo.js').createDemo();
 let server,timer;
 try{
  server=await startMonitor(demo.car,{port,demo:true});
  port=server.address().port;
  timer=setInterval(demo.step,1000/60);
 }catch(err){
  if(err.code!=='EADDRINUSE')throw err;
  const response=await fetch('http://127.0.0.1:'+port+'/telemetry',{
   signal:AbortSignal.timeout(2000),redirect:'error'
  });
  const frame=response.ok&&await response.json().catch(()=>null);
  if(!Array.isArray(frame?.est)||typeof frame.demo!=='boolean')
   throw Error('Another application is using port '+port+'. Close it and try again.');
 }
 try{
  await open('http://127.0.0.1:'+port);
 }finally{
  clearInterval(timer);
  server?.close();
  server?.closeAllConnections();
 }
}

function launchDesktop(){
 desktopSession().catch(err=>{
  console.error(err.message);
  const dialog=spawnSync('zenity',['--error','--title=Car Monitor','--no-markup','--text',err.message]);
  if(dialog.error)spawnSync('xmessage',['-center','Car Monitor\n'+err.message]);
  process.exitCode=1;
 });
}

// Standalone sensor viewer: one JSON sample per line. Never apply commands.
function readSamples(car,input){
 const lines=createInterface({input});
 lines.on('line',line=>{
  if(!line.trim())return;
  let sample;
  try{sample=JSON.parse(line)}catch{sample=null}
  for(const [key,Type,limit] of [['rangeMM',Uint16Array,65535],['rgba',Uint8ClampedArray,255]]){
   const values=sample?.[key];
   if(Array.isArray(values)&&values.every(v=>Number.isInteger(v)&&v>=0&&v<=limit))
    sample[key]=new Type(values);
  }
  car.sense(sample);
 });
}

async function main(args){
 if(args.some(a=>!['--kiosk','--demo'].includes(a)))
  throw Error('Usage: node monitor.js [--demo] [--kiosk]');
 const demo=args.includes('--demo')?require('./monitor/demo.js').createDemo():null;
 const car=demo?demo.car:createCar();
 const server=await startMonitor(car,{kiosk:args.includes('--kiosk'),demo:!!demo});
 console.log('Car monitor at http://127.0.0.1:'+server.address().port,
  demo?'(demo)':'(reading sensor samples from stdin)');
 if(demo)setInterval(demo.step,1000/60);
 else readSamples(car,process.stdin);
}

if(require.main===module)main(process.argv.slice(2)).catch(err=>{
 console.error(err.message);process.exitCode=1;
});
module.exports={startMonitor,desktopSession,launchDesktop};
