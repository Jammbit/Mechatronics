'use strict';
// The browser and viewer stay outside the controller job. A private
// browser pipe carries measurements. No listening socket is required.
const fs=require('node:fs'), path=require('node:path');
const {spawn,spawnSync}=require('node:child_process'),os=require('node:os');
const {createInterface}=require('node:readline');
const {pathToFileURL}=require('node:url');
const {scanBytes}=require('../car/x2.js');
const HEADER=24,PIXELS=512*210*4,MAX_PACKET=HEADER+scanBytes+PIXELS;
const SENSOR_LENGTHS=[HEADER,HEADER+scanBytes,HEADER+PIXELS,MAX_PACKET];
function startController(file='driver.cjs'){
 if(process.platform!=='win32'||process.arch!=='x64')throw Error('Use 64-bit Node.js on Windows for the capped simulator.');
 if(Number(process.versions.node.split('.')[0])<18)throw Error('Node.js 18 or newer is required.');
 const csc=path.join(process.env.SystemRoot,'Microsoft.NET','Framework64','v4.0.30319','csc.exe');
 const dir=fs.mkdtempSync(path.join(os.tmpdir(),'RC-Lab-'));
 const exe=path.join(dir,'Limits.exe');
 const compilation=spawnSync(csc,['/nologo','/platform:x64','/out:'+exe,path.join(__dirname,'Limits.cs')],
    {windowsHide:true,encoding:'utf8'});
 if(compilation.status!==0)throw Error('Could not build Windows limit supervisor. '+(compilation.error||compilation.stdout+compilation.stderr));
 const child=spawn(exe,[process.execPath,path.join(__dirname,file)],{cwd:__dirname,
    windowsHide:true,stdio:['pipe','pipe','inherit']});
 let limits,alive=true,waiting=null,rdy,fail;
 const ready=new Promise((resolve,reject)=>{rdy=resolve;fail=reject});
 const timer=setTimeout(()=>die(Error('No verified controller was started.')),15000);
 function die(err){
  if(!alive)return;
  alive=false;clearTimeout(timer);fail(err);
  if(waiting){waiting.reject(err);waiting=null}
  child.stdin.end();
 }
 const lines=createInterface({input:child.stdout});
 lines.on('line',s=>{
    if(!alive)return;
    if(s.startsWith('LIMITS ')){
     const [slots,logical,quota,bytes,pid]=s.slice(7).split(' ').map(Number);
     if(slots<1||slots>4||!Number.isInteger(logical)||logical<slots||
       quota!==Math.floor(1000*slots/logical)||bytes!==2147483648||!pid){
       die(Error('Limit readback was inconsistent.'));return;
     }
     limits={slots,logical,quota,bytes,pid};
     console.log('Verified Windows job | '+slots+' logical processors | '+(quota/100).toFixed(2)+'% of the host CPU | 2 GiB commit | PID '+pid);
    }else if(s==='READY'&&limits){
     clearTimeout(timer);rdy(limits);
    }else if(waiting){
     const w=waiting;waiting=null;
     try{const v=JSON.parse(s);if(!v.cmd)throw Error('Missing actuator response');w.resolve(v)}
     catch(e){w.reject(e);die(e)}
    }else die(Error('Unexpected driver response.'));
 });
 child.once('error',die);
 child.stdin.on('error',die);
 child.on('exit',code=>{
    die(Error('Capped controller exited ('+code+').'));
    // Remove only the specific compiler output created in this invocation.
    setTimeout(()=>{try{fs.unlinkSync(exe);fs.rmdirSync(dir)}catch{}},100);
 });
 function send(kind,payload){
   if(!alive||!limits||waiting)return Promise.reject(Error('Controller unavailable or busy.'));
   if(payload.length>MAX_PACKET)return Promise.reject(Error('Packet too long.'));
   const head=Buffer.alloc(5);head.writeUInt32LE(payload.length);head[4]=kind;
   return new Promise((resolve,reject)=>{
     waiting={resolve,reject};child.stdin.write(Buffer.concat([head,payload]));
   });
 }
 return {ready,send,close:()=>die(Error('Closed')),child};
}
// Keep the browser library offline and unpack it once per checkout.
function prepareViewer(){
 const dir=path.join(__dirname,'vendor');
 const target=path.join(dir,'playwright-core');
 if(fs.existsSync(target))return;
 const archive=path.join(__dirname,'playwright-core-1.59.1.zip');
 const sha=require('node:crypto').createHash('sha256').update(fs.readFileSync(archive)).digest('hex');
 if(sha!=='4ae4c79270e85523400241465b71389e819667f25f31a035e9029e235a651d21')throw Error('Playwright archive checksum mismatch. Restore the ZIP from the repository.');
 fs.mkdirSync(dir,{recursive:true});
 const work=fs.mkdtempSync(path.join(dir,'unpack-'));
 try{
  const tar=path.join(process.env.SystemRoot,'System32','tar.exe');
  const r=spawnSync(tar,['-xf',archive,'-C',work],{windowsHide:true,encoding:'utf8'});
  if(r.status!==0)throw Error('Could not extract Playwright. '+(r.error||r.stderr));
  if(!fs.existsSync(target))fs.renameSync(path.join(work,'playwright-core'),target);
 }finally{fs.rmSync(work,{recursive:true,force:true})}
}
async function openLab({headless=false}={}){
 prepareViewer();
 const {chromium}=require('./vendor/playwright-core');
 const file=pathToFileURL(path.join(__dirname,'viewer.html')).href;
 const box=startController();
 let browser,closing;
 function close(){
  if(!closing)closing=Promise.resolve().then(async()=>{
    box.close();
    process.removeListener('SIGINT',close);
    process.removeListener('SIGTERM',close);
    if(browser)await browser.close().catch(()=>{});
  });
  return closing;
 }
 try{
  const limits=await box.ready;
  const issues=[];
  for(const channel of ['chrome','msedge']){
   try{
    browser=await chromium.launch({channel,headless,timeout:15000,
       args:headless?['--disable-gpu']:['--start-maximized']});
    break;
   }catch(e){issues.push(e.message.split('\n')[0])}
  }
  if(!browser)throw Error('Install Chrome or Microsoft Edge for the 3D view.\n'+issues.join('\n'));
  if(box.child.exitCode!==null)throw Error('The controller stopped during startup.');
  const page=await browser.newPage({viewport:headless?{width:1440,height:900}:null});
  process.once('SIGINT',close);process.once('SIGTERM',close);
  browser.once('disconnected',close);page.once('close',close);page.once('crash',close);
  box.child.once('exit',code=>{
    if(!closing)console.error('Controller exited ('+code+'). Closing simulation.');
    close();
  });
  await page.exposeBinding('rcExchange',async({frame,page:sender},kind,payload)=>{
    if(sender!==page||frame!==page.mainFrame()||frame.url()!==file)throw Error('Wrong viewer.');
    const sensor=kind==='sensor';
    if(typeof payload!=='string'||(!sensor&&kind!=='operator')||payload.length>(sensor?4*Math.ceil(MAX_PACKET/3):128))
       throw Error('Invalid channel or length.');
    const bytes=Buffer.from(payload,sensor?'base64':'utf8');
    if(sensor?!SENSOR_LENGTHS.includes(bytes.length):bytes.length>128)
       throw Error('Invalid packet.');
    return JSON.stringify(await box.send(sensor?0:1,bytes));
  });
  await page.addInitScript(profile=>{window.rcLimits=profile},limits);
  await page.goto(file);
  console.log('RC Lab is running. Close its browser window to stop.');
  return {page,close,limits};
 }catch(e){await close();throw e}
}
if(require.main===module)openLab().catch(err=>{console.error(err.message);process.exitCode=1});
module.exports={startController,openLab};
