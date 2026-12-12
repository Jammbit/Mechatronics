// The browser draws the scene and emulates the physical car. The controller lives
// in a separate, limited process and receives fixed-format instrument packets.
const $=s=>document.getElementById(s), text=(key,value)=>{$(key).textContent=value};
const sim=new Rig();
const pilot={status:'Starting',cmd:{speed:0,steer:0},est:[0,0,0],manual:false,goal:null,plans:0,
  scans:0,age:Infinity,learned:[],recent:[],cloud:[],path:[],trail:[],origin:[LIDAR,0],
  travel:0,v:0,ticks:0,yaw:0,front:RANGE,cleared:0};
sim.path=[];sim.cloud=[];sim.trail=[];
const commands=[];
const profile=window.rcLimits||{};
let ready=true,failed=false,manual=false,lastPacket=null,prime=true;
let scanCopy=null,frameTime=null;
const schedule=(action,goal)=>commands.push(goal?{action,goal:goal.slice()}:{action});
schedule('start');schedule('goal',[7,0]);
const toDisplay=p=>[p[0]+home[0],p[1]+home[1],...p.slice(2)];
function showFailure(){
 failed=true;ready=false;pilot.cmd={speed:0,steer:0};sim.speed=0;
 text('state','Controller stopped');text('tip','Close this tab and use Start RC Lab.cmd');
 text('lockTitle','Limits unavailable');$('cap').classList.add('warn');
}
if(!profile.bytes||!window.rcExchange)showFailure();
function encodeSample(bytes){
 if(typeof bytes.toBase64==='function')return bytes.toBase64();
 let binary='';
 for(let i=0;i<bytes.length;i+=16384)
    binary+=String.fromCharCode(...bytes.subarray(i,i+16384));
 return btoa(binary);
}
async function exchange(kind,body){
 if(failed)return;
 const deadline=setTimeout(showFailure,4000);
 try{
  const packed=kind==='sensor'?encodeSample(body):body;
  const data=JSON.parse(await window.rcExchange(kind,packed));
  if(failed)return;
  if(data.age===null)data.age=Infinity;
  Object.assign(pilot,data);
  if(data.cloud){
   sim.path=data.path.map(p=>({to:toDisplay(p)}));sim.trail=data.trail.map(toDisplay);
   sim.goal=data.goal?toDisplay(data.goal):null;sim.cloud=data.cloud.map(toDisplay);
  }
 }catch(e){console.error(e.message);showFailure()}
 finally{clearTimeout(deadline)}
}
function capture(){
 render(preview,sim,{mode:'camera'});
 fp.putImageData(camBuffer,0,0);
 return camBuffer.data.slice();
}
async function sample(){
 const p=sim.sample(capture);
 lastPacket={time:p.time,ticks:p.ticks,gyroZ:p.gyroZ};
 const buffers=[];
 if(p.rangeMM){scanCopy={time:p.time,mm:Array.from(p.rangeMM)};buffers.push(p.rangeMM.buffer)}
 if(p.rgba){frameTime=p.time;buffers.push(p.rgba.buffer)}
 const header=new ArrayBuffer(24),dv=new DataView(header);
 dv.setFloat64(0,p.time,true);dv.setFloat64(8,p.ticks,true);dv.setFloat64(16,p.gyroZ,true);
 const packet=new Uint8Array(24+buffers.reduce((n,b)=>n+b.byteLength,0));
 packet.set(new Uint8Array(header));let at=24;
 for(const buf of buffers){packet.set(new Uint8Array(buf),at);at+=buf.byteLength}
 await exchange('sensor',packet);
 if(!failed)observeErrors();
}
async function processCommands(){
 while(commands.length){
  const action=commands.shift();
  if(action.action==='start'||action.action==='forget'){
   sim.reset();prime=true;credit=0;scanCopy=null;frameTime=null;lastPacket=null;
  }
  await exchange('operator',JSON.stringify(action));
 }
 if(prime){prime=false;await sample()}
}
async function step(){
 const gas=(keys.w?1:0)-(keys.s?1:0),steering=(keys.a?1:0)-(keys.d?1:0);
 const drive=manual?{speed:gas*(gas<0?.6:1.1),steer:steering*.50}:pilot.cmd;
 sim.tick(drive);await sample();
}
