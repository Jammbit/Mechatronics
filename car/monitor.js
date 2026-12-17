'use strict';
// Optional, local, read-only display. Requiring the controller starts no server.
const fs=require('node:fs');
const path=require('node:path');
const http=require('node:http');
const {once}=require('node:events');
const {homedir}=require('node:os');
const {spawn}=require('node:child_process');
const {createInterface}=require('node:readline');
const {createCar}=require('./index.js');
const {createFeed}=require('./monitor/feed.js');

async function openKiosk(url){
 // A normal Chromium window already open on the Pi can absorb the kiosk launch.
 const profile=path.join(homedir(),'.config','rc-lab-monitor');
 const args=['--kiosk','--no-first-run','--no-default-browser-check','--disable-background-mode',
  '--user-data-dir='+profile,url];
 for(const command of ['chromium','chromium-browser']){
  const browser=spawn(command,args,{stdio:'ignore'});
  browser.unref();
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

async function startMonitor(car,{port=8080,kiosk=false,label=''}={}){
 const files=new Map([['/',['text/html',fs.readFileSync(path.join(__dirname,'Car Monitor.html'))]]]);
 files.set('/motion.js',['text/javascript',fs.readFileSync(path.join(__dirname,'motion.js'))]);
 for(const name of ['screen.css','map.js','scan-memory.js','serial.js','display.js']){
  files.set('/monitor/'+name,[name.endsWith('.css')?'text/css':'text/javascript',
   fs.readFileSync(path.join(__dirname,'monitor',name))]);
 }
 const server=http.createServer((req,res)=>{
  res.setHeader('Cache-Control','no-store');
  res.setHeader('Content-Security-Policy',"default-src 'self'; frame-ancestors 'none'");
  res.setHeader('Cross-Origin-Resource-Policy','same-origin');
  if(!/^(127\.0\.0\.1|localhost)(:\d+)?$/.test(req.headers.host))return res.writeHead(403).end();
  if(req.method!=='GET')return res.writeHead(405,{Allow:'GET'}).end();
  if(req.url==='/live'&&!label)return res.end('rc-lab-controller');
  if(req.url==='/favicon.ico')return res.writeHead(204).end();
  if(req.url==='/camera'){
   const pixels=feed.pixels();
   if(!pixels)return res.writeHead(204).end();
   res.writeHead(200,{'Content-Type':'application/octet-stream'});
   return res.end(pixels);
  }
  if(req.url==='/sensors'){
   res.writeHead(200,{'Content-Type':'application/json'});
   return res.end(JSON.stringify(feed.sensors()));
  }
  if(req.url==='/telemetry'){
   res.writeHead(200,{'Content-Type':'application/json'});
   return res.end(JSON.stringify(feed.telemetry()));
  }
  const file=files.get(req.url);
  if(!file)return res.writeHead(404).end();
  res.writeHead(200,{'Content-Type':file[0]+'; charset=utf-8'});
  res.end(file[1]);
 });
 server.listen(port,'127.0.0.1');
 await once(server,'listening');
 const feed=createFeed(car,label);
 server.once('close',feed.close);
 const url='http://127.0.0.1:'+server.address().port;
 if(kiosk)openKiosk(url).catch(err=>console.error(err.message,'Open',url,'on the Pi desktop.'));
 return server;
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
 if(args.some(a=>a!=='--kiosk'))throw Error('Usage: node monitor.js [--kiosk]');
 const car=createCar();
 const server=await startMonitor(car,{kiosk:args.includes('--kiosk')});
 console.log('Car monitor at http://127.0.0.1:'+server.address().port,
  '(reading sensor samples from stdin)');
 readSamples(car,process.stdin);
}

if(require.main===module)main(process.argv.slice(2)).catch(err=>{
 console.error(err.message);process.exitCode=1;
});
module.exports={startMonitor};
