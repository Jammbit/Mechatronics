const opt={mode:'orbit',az:-.86,el:.52,zoom:.86,explode:0,laser:false,route:true};
const stage=$('stage'),world=$('world'),canvas=$('overlay'),screen2=world.getContext('2d',{alpha:false}),
      g=canvas.getContext('2d'),mini=$('map'),ctx=mini.getContext('2d'),feed=$('feed'),fp=feed.getContext('2d',{alpha:false});
let view,mainBuffer,preview=new View(512,210),camBuffer=new ImageData(new Uint8ClampedArray(preview.pix.buffer),512,210);
feed.width=512;feed.height=210;
let paused=false,explode=false,labels=false,place=false,drag=null,keys={},messageTimer,dirty=true;
function notice(s){clearTimeout(messageTimer);text('notice',s);$('notice').style.display='block';messageTimer=setTimeout(()=>$('notice').style.display='none',2400)}
function resize(){
 const w=stage.clientWidth,h=stage.clientHeight,s=min(1.55,sqrt(1280000/(w*h)));
 const width=max(1,round(w*s)),height=max(1,round(h*s));
 world.width=width;world.height=height;
 view=new View(width,height);
 mainBuffer=new ImageData(new Uint8ClampedArray(view.pix.buffer),width,height);
 canvas.width=w*2;canvas.height=h*2;g.setTransform(2,0,0,2,0,0);
 dirty=true;
}
resize();window.addEventListener('resize',resize);
function btn(id,v){$(id).classList.toggle('active',v);$(id).setAttribute('aria-pressed',String(v))}
function setView(m){
 opt.mode=m;dirty=true;
 if(m==='camera'){opt.laser=false;btn('laser',false)}
 for(let b of document.querySelectorAll('[data-view]'))b.classList.toggle('active',b.dataset.view===m);
 if(m!=='orbit'){explode=false;opt.explode=0;labels=false;btn('explode',false);btn('labels',false)}
 text('tip',m==='orbit'?'Drag to orbit   ·   Scroll to zoom':m==='camera'?'Front camera   ·   Simulated view':m==='map'?'Click the course to set a goal or place an obstacle':'Chase camera   ·   Scroll to zoom');
}
for(let b of document.querySelectorAll('[data-view]'))b.onclick=()=>setView(b.dataset.view);
$('resetView').onclick=()=>{setView('orbit');opt.az=-.86;opt.el=.52;opt.zoom=.86};
feed.onclick=()=>setView(opt.mode==='camera'?'orbit':'camera');
$('laser').onclick=()=>{if(opt.mode==='camera')setView('orbit');opt.laser=!opt.laser;btn('laser',opt.laser);dirty=true};
$('labels').onclick=()=>{setView('orbit');labels=!labels;btn('labels',labels)};
$('explode').onclick=()=>{
 setView('orbit');explode=!explode;btn('explode',explode);
 if(explode){opt.el=.58;opt.zoom=.91;labels=true;btn('labels',true)}
 else{labels=false;btn('labels',false)}
};
function pause(value){
 paused=value;keys={};text('play',value?'Resume':'Pause');dirty=true;
}
$('play').onclick=()=>{if(pilot.status==='Arrived'&&!paused)restart();else pause(!paused)};
function restart(forget=false){
 manual=false;schedule(forget?'forget':'start');schedule('goal',[7,0]);pause(false);
}
function takeOver(){
 if(!manual){schedule('manual');manual=true}
 pause(false);
}
$('restart').onclick=()=>restart();
$('manual').onclick=takeOver;
$('auto').onclick=()=>{
 if(pilot.status==='Arrived'){restart();return}
 manual=false;schedule('goal',pilot.goal||[7,0]);pause(false);
};
$('lidarPower').onclick=()=>{
 sim.lidarOn=!sim.lidarOn;dirty=true;
 text('lidarPower',sim.lidarOn?'Disconnect LiDAR':'Reconnect LiDAR');
 notice(sim.lidarOn?'Scanner connected. Waiting for the next sweep.':'Scanner disconnected. No new ranges will be sent.');
};
$('setGoal').onclick=()=>setTool(false);
$('box').onclick=()=>setTool('box');
$('desk').onclick=()=>setTool('desk');
const legDiameter=()=>Number($('diameter').value)/1000;
$('diameter').onchange=()=>text('legGap','At '+(legDiameter()/abs(X2.step)).toFixed(2)+' m, beams are '+$('diameter').value+' mm apart.');
$('diameter').onchange();
$('deskTest').onclick=()=>{
 sim.boxes=[];sim.desks=deskCourse(legDiameter());
 setTool(false);setView('map');restart();
 notice('Two desks · Eight legs · '+$('diameter').value+' mm diameter');
};
const stopHints={
 'Goal blocked':'Move the goal farther from obstacles.',
 'Low clearance':'The car needs more space to turn. Check the map.',
 'No clear route':'No route through the mapped gaps. Try a closer goal.',
 'Search limit':'Route search limit reached. Try a nearer waypoint.',
 'Motion stalled':'No wheel movement. Check the route and set a new goal.',
 'LiDAR timeout':'Waiting for a fresh LiDAR scan.',
 'Sensor fault':'Sensor readings invalid. Restart to try again.'
};
function updateHint(){
 const reason=stopHints[pilot.status];
 $('mapHint').classList.toggle('warning',!place&&!!reason);
 const hint=place?'Click to add a '+place+'. Click it again to remove it.':
  reason||(pilot.status==='Planning'?'Checking routes through the map…':'Click the map to choose a destination.');
 if($('mapHint').textContent!==hint)text('mapHint',hint);
}
function setTool(b){
 $('legControl').hidden=b!=='desk';
 place=b;btn('setGoal',!b);btn('box',b==='box');btn('desk',b==='desk');
 updateHint();
}
$('remove').onclick=()=>{
 sim.boxes=[];sim.desks=[];dirty=true;notice('Props removed. Watch the next scans.');
};
$('clear').onclick=()=>{restart(true);notice('Cleared saved observations. Starting again.')};
function choose(x,y){
 if(x<0||x>=9||y<0||y>=5.6)return;
 if(place){
  const ok=place==='desk'?sim.toggleDesk(x,y,legDiameter()):sim.toggleBox(x,y);
  if(!ok)notice('Keep clear of walls, other props, the car and start.');
  else if(place==='desk'&&opt.mode!=='map')setView('map');
  dirty=true;
 }else{
  manual=false;schedule('goal',[x-home[0],y-home[1]]);pause(false);
 }
}
mini.onclick=e=>{const b=mini.getBoundingClientRect();choose((e.clientX-b.left)/b.width*9,(b.bottom-e.clientY)/b.height*5.6)};
stage.onpointerdown=e=>{
 if(e.target!==world)return;
 if(opt.mode==='map'){
  const b=stage.getBoundingClientRect();
  choose(4.5+((e.clientX-b.left)/b.width-.5)*view.w*6.8/view.k,2.8+(.5-(e.clientY-b.top)/b.height)*view.h*6.8/view.k);
  return;
 }
 if(opt.mode!=='orbit')return;
 stage.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,opt.az,opt.el];stage.classList.add('dragging');
};
stage.onpointermove=e=>{if(drag){opt.az=drag[2]-(e.clientX-drag[0])*.009;opt.el=clamp(drag[3]+(e.clientY-drag[1])*.007,.08,1.55);dirty=true}};
stage.onpointercancel=stage.onlostpointercapture=stage.onpointerup=()=>{drag=null;stage.classList.remove('dragging')};
stage.onwheel=e=>{if(['orbit','follow'].includes(opt.mode)){e.preventDefault();opt.zoom=clamp(opt.zoom*Math.exp(e.deltaY*.001),.49,2.7);dirty=true}};
function manualKey(k,v){
 if(v){if(!manual)takeOver();if(paused)pause(false)}
 keys[k]=v;
}
const aliases={arrowup:'w',arrowdown:'s',arrowleft:'a',arrowright:'d'};
function getKey(e){let k=e.key.toLowerCase();return aliases[k]||k}
window.addEventListener('keydown',e=>{
 if($('tuning').open||$('limits').open||$('guide').open||$('packet').open||e.ctrlKey||e.metaKey||e.altKey)return;
 if(e.code==='Space'){e.preventDefault();if(!e.repeat)pause(!paused);return}
 let k=getKey(e);if(['w','a','s','d'].includes(k)){e.preventDefault();manualKey(k,true)}
});
window.addEventListener('keyup',e=>manualKey(getKey(e),false));
window.addEventListener('blur',()=>{keys={}});
for(let b of document.querySelectorAll('[data-key]')){
 b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);manualKey(b.dataset.key,true)};
 b.onpointercancel=b.onlostpointercapture=b.onpointerup=()=>manualKey(b.dataset.key,false);
}
let prior;
// Viewer-only instrumentation. This runs after a sensor exchange and has
// no return path into the measurement packet or the driving process.
const errors=[];
function observeErrors(){
 if(!pilot.odometer)return;
 if(errors.length&&sim.t<=errors.at(-1)[0])errors.length=0;
 const cm=p=>100*distance(toDisplay(p),sim.pose);
 errors.push([sim.t,cm(pilot.odometer),cm(pilot.est)]);
 if(errors.length>601)errors.shift();
}
function errorPlot(){
 const q=$('errorPlot').getContext('2d');
 q.setTransform(2,0,0,2,0,0);q.clearRect(0,0,450,109);
 const top=max(4,Math.ceil(max(0,...errors.map(a=>max(a[1],a[2])))/4)*4);
 const end=errors.at(-1)?.[0]||0,span=min(10,max(1,end));
 const x=t=>60+376*(1+(t-end)/span),y=n=>81-n/top*66;
 q.font='11px Segoe UI, sans-serif';q.fillStyle='#aec0d4';q.strokeStyle='#293a48';
 for(const n of [0,top/2,top]){
  q.textAlign='right';q.fillText(n+' cm',51,y(n)+4);
  q.beginPath();q.moveTo(60,y(n));q.lineTo(436,y(n));q.stroke();
 }
 q.fillText('Now',436,101);q.textAlign='left';q.fillText(span.toFixed(1)+' s ago',60,101);
 q.lineWidth=2;q.lineJoin='round';
 for(const i of [1,2]){
  q.strokeStyle=i===1?'#ffbc6c':'#5ce2d2';q.beginPath();
  for(const pt of errors)q.lineTo(x(pt[0]),y(pt[i]));
  q.stroke();
 }
}
function tune(){
 sim.play=Number($('playRange').value);
 sim.disturbance=Number($('variation').value)/100;
 text('playBadge',sim.play+'° play');text('playOut',sim.play+'°');
 text('variationOut',$('variation').value+'%');
}
$('playRange').oninput=$('variation').oninput=tune;
$('defaultMotion').onclick=()=>{$('playRange').value=6;$('variation').value=100;tune()};
$('motion').onclick=()=>{
 if(failed)return;
 prior=paused;pause(true);
 const angle=x=>(x/DEG).toFixed(1)+'°';
 text('requested',angle(sim.request));text('shaft',angle(sim.shaft));
 text('wheelAngle',angle(sim.steer));text('trim',angle(pilot.trim||0));
 text('wheelSlip',(100*sim.slip).toFixed(1)+'%');text('fixCount',pilot.corrections||0);
 text('turnRadius',pilot.radius?round(100*pilot.radius)+' cm':'–');
 tune();errorPlot();$('tuning').showModal();
};
$('closeMotion').onclick=()=>$('tuning').close();
$('tuning').onclose=()=>pause(prior);
$('skid').onclick=()=>{
 if(failed)return;
 if(pilot.status==='Arrived'){notice('Set another goal or restart to try the slip test.');return}
 sim.triggerSlip();dirty=true;
 notice(paused||!sim.speed?'Slip test ready for the next movement.':'Traction reduced for 32 cm of wheel travel.');
};
$('cap').onclick=()=>{
 if(failed)return;
 prior=paused;pause(true);
 const b=pilot.budget;
 if(!b){pause(prior);return}
 text('pCores',profile.slots+' of '+profile.logical);
 text('pQuota',(profile.quota/100).toFixed(2)+'% of host');
 text('pRSS',(b.rss/1048576).toFixed(1)+' MiB');
 text('pPeak',b.peak.toFixed(2)+' ms');text('pExcess',b.excess+' / '+b.frames);
 $('limits').showModal();
};
$('closeLimits').onclick=()=>$('limits').close();
$('limits').onclose=()=>pause(prior);
$('inspect').onclick=()=>{
 if(!lastPacket||frameTime===null){notice('Waiting for sensors');return}
 prior=paused;pause(true);
 text('motionData',JSON.stringify(lastPacket,null,2)+'\nTime in seconds · left rear ticks · gyro Z in rad/s');
 $('inputFrame').src=feed.toDataURL();
 text('cameraData','t = '+frameTime.toFixed(3)+' s   ·   RGBA   ·   512 × 210 pixels');
 text('rangeData',scanCopy?'t = '+scanCopy.time.toFixed(3)+' s   ·   '+scanCopy.mm.length+' beams'+
  (lastPacket.time-scanCopy.time>.32?'   ·   STALE':'')+'\n'+
  Array.from({length:ceil(X2.count/10)},(_,i)=>(i*3600/X2.count).toFixed(1).padStart(5,' ')+'°   '+scanCopy.mm.slice(i*10,i*10+10).map(n=>String(n).padStart(4,' ')).join(' ')).join('\n'):'No sweep received');
 $('packet').showModal();
};
$('closePacket').onclick=()=>$('packet').close();
$('packet').onclose=()=>pause(prior);
$('help').onclick=()=>{prior=paused;pause(true);$('guide').showModal()};
$('closeHelp').onclick=()=>$('guide').close();
$('guide').onclose=()=>pause(prior);
function mapDraw(){
 const q=ctx;
 q.setTransform(90,0,0,-90,0,504);
 q.fillStyle='#0c151d';q.fillRect(0,0,9,5.6);
 q.strokeStyle='#24333e';q.lineWidth=.013;q.beginPath();
 for(let x=0;x<10;x++){q.moveTo(x,0);q.lineTo(x,5.6)}
 for(let y=0;y<6;y++){q.moveTo(0,y);q.lineTo(9,y)}
 q.stroke();
 // Show observations in the start frame. The scene objects never get drawn here.
 q.translate(1,2.8);
 q.fillStyle='#48b5ac';for(let [x,y] of pilot.learned)q.fillRect(x-.05,y-.05,.103,.103);
 q.fillStyle='#f4b965';for(let [x,y] of pilot.recent)q.fillRect(x-.05,y-.05,.103,.103);
 if(pilot.age<=.32){q.fillStyle='#22dcbc0d';q.beginPath();
 for(let [x,y] of pilot.cloud)q.lineTo(x,y);q.closePath();q.fill();
 q.strokeStyle='#39c5ad46';q.lineWidth=.013;q.beginPath();
 pilot.cloud.forEach(([x,y],i)=>{if(i%12===0){q.moveTo(...pilot.origin);q.lineTo(x,y)}});q.stroke();
 q.fillStyle='#90f8e8';for(let [x,y,r] of pilot.cloud)if(r<RANGE)q.fillRect(x-.02,y-.02,.04,.04);
 }
 q.strokeStyle='#ffe7a9';q.lineWidth=.022;
 for(const [x,y] of pilot.points||[]){q.beginPath();q.arc(x,y,.095,0,TAU);q.stroke()}
 q.strokeStyle='#719de4';q.lineWidth=.045;q.beginPath();
 for(let p of pilot.trail)q.lineTo(p[0],p[1]);q.stroke();
 q.strokeStyle='#55e1cc';q.setLineDash([.16,.095]);q.lineWidth=.05;q.beginPath();
 q.moveTo(pilot.est[0],pilot.est[1]);for(let seg of pilot.path)q.lineTo(seg[0],seg[1]);q.stroke();q.setLineDash([]);
 if(pilot.goal){
  const [gx,gy]=pilot.goal;q.strokeStyle='#ff7f44';q.lineWidth=.05;q.beginPath();q.arc(gx,gy,.18,0,TAU);q.stroke();
  q.fillStyle='#ff7f44';q.beginPath();q.arc(gx,gy,.073,0,TAU);q.fill();
 }
 const [x,y,a]=pilot.est;
 q.save();q.translate(x,y);q.rotate(a);q.fillStyle='#fff';q.strokeStyle='#101c23';q.lineWidth=.032;
 q.beginPath();q.moveTo(.42,0);q.lineTo(-.12,.18);q.lineTo(-.045,0);q.lineTo(-.12,-.18);q.closePath();q.fill();q.stroke();q.restore();
}
function annotate(){
 let w=stage.clientWidth,h=stage.clientHeight;
 g.clearRect(0,0,w,h);
 if(opt.mode==='map'&&sim.desks.length){
  // Viewer-only cutaway. The small occupancy map above uses controller data.
  const pixel=(x,y)=>{
   const p=view.project([x,y,.008]);return [p[0]*w/view.w,p[1]*h/view.h];
  };
  g.save();
  for(const d of sim.desks){
   const [x,y]=pixel(d.x-.62,d.y+.36),[u,v]=pixel(d.x+.62,d.y-.36);
   g.beginPath();g.roundRect(x,y,u-x,v-y,5);
   g.fillStyle='rgba(226,159,72,.14)';g.fill();
   g.setLineDash([5,3]);g.strokeStyle='#8c501c';g.lineWidth=1.4;g.stroke();g.setLineDash([]);
   for(const [a,b] of d.legs){
    const [l,t]=pixel(a,b);
    g.fillStyle='#1b2a36';g.strokeStyle='#ffbd58';g.lineWidth=1.7;
    g.beginPath();g.arc(l,t,4,0,TAU);g.fill();g.stroke();
   }
   const [carX,carY]=pixel(...offset(sim.pose,.134));
   if(u-x>87&&(abs(carX-(x+u)/2)>75||abs(carY-y+14)>38)){
    const cx=(x+u)/2,ty=y-23;
    g.fillStyle='#22313cee';g.beginPath();g.roundRect(cx-41,ty,82,19,5);g.fill();
    g.fillStyle='#ffdb9b';g.textBaseline='middle';g.textAlign='center';g.font='600 11px Segoe UI, Arial';
    g.fillText('Ø '+round(d.legs[0][2]*2000)+' mm legs',cx,ty+9);
   }
  }
  g.restore();
 }
 if(!labels||opt.mode!=='orbit')return;
 let sides=[[],[]];
 const m=rz(sim.pose[2],[sim.pose[0],sim.pose[1],0]);
 for(let [name,x,y,z,k] of pivots){
  let [sx,sy,dep]=view.project(apply(m,[x,y,z+opt.explode*k]));
  if(dep<near)continue;sx*=w/view.w;sy*=h/view.h;
  sides[sx>w/2?1:0].push({name,sx,sy});
 }
 g.font=(w<560?'10':'12')+'px Segoe UI,Arial';g.textBaseline='middle';g.lineWidth=1.3;
 sides.forEach((items,j)=>{
  items.sort((a,b)=>a.sy-b.sy);
  items.forEach(({name,sx,sy},i)=>{
   const bw=g.measureText(name).width+16,px=j?w-bw-12:12,py=60+(h-103)*(i+.5)/items.length,tx=j?px:px+bw;
   g.strokeStyle='#253746bc';g.beginPath();g.moveTo(sx,sy);g.lineTo(tx+(j?-12:12),py);g.lineTo(tx,py);g.stroke();
   g.fillStyle='#101b24f0';g.beginPath();g.roundRect(px,py-11,bw,22,5);g.fill();
   g.fillStyle='white';g.fillText(name,px+8,py);
   g.fillStyle='#ff7034';g.strokeStyle='white';g.beginPath();g.arc(sx,sy,3.5,0,TAU);g.fill();g.stroke();
  });
 });
}
function readings(){
 if(failed)return;
 if(errors.length){
  const [,raw,fused]=errors.at(-1);
  text('rawError',raw.toFixed(1)+' cm');text('fixedError',fused.toFixed(1)+' cm');
 }
 $('skid').classList.toggle('active',sim.skid>0);
 text('skid',sim.skid>0?'Slipping':'Slip test');
 const b=pilot.budget;
 if(b){
  $('cap').classList.toggle('warn',b.held);
  text('lockState',b.held?'Over budget':'Capped');
  text('usage',Math.round(b.rss/1048576)+' MiB RSS');
  text('work',b.last.toFixed(2)+' / 16.67 ms');
  text('late',b.excess+' late');text('held',b.skipped+' brake ticks');
  $('load').style.width=clamp(b.last*6,0,100)+'%';
 }
 const arrived=pilot.status==='Arrived',stale=pilot.age>.32;
 const delayed=pilot.budget?.held&&!manual&&pilot.status==='Navigating';
 text('state',paused?'Paused':delayed?'Budget stop':pilot.status);text('statusTime',sim.t.toFixed(1)+' s');
 $('dot').style.background=paused||stale||arrived||delayed||stopHints[pilot.status]?'#ffab67':'#65e7d7';
 updateHint();
 text('play',paused?'Resume':arrived?'Run again':'Pause');
 btn('auto',!manual);btn('manual',manual);$('manualTouch').classList.toggle('visible',manual);
 text('speed',pilot.v.toFixed(2));text('steer',Math.abs(sim.steer/DEG).toFixed(1)+'°'+(sim.steer>0?' L':sim.steer<0?' R':''));
 text('gyro',(pilot.yaw/DEG).toFixed(1));text('encoder',pilot.ticks);
 text('range',stale||pilot.front>=RANGE?'—':pilot.front.toFixed(2));text('travel',pilot.travel.toFixed(2));
 text('known',pilot.learned.length+' saved');text('plans',pilot.plans+(pilot.plans===1?' plan':' plans'));
 text('scaninfo',stale?'No scan':'X2 · '+X2.hz+' Hz · '+pilot.scans+' scans');
 text('counts',pilot.recent.length+' provisional  ·  '+pilot.cleared+' cleared'+(pilot.savedOK?'':'  ·  session only'));
 text('xy','x '+pilot.est[0].toFixed(2)+'   y '+pilot.est[1].toFixed(2)+' m');
 text('age',stale?'No scan':Math.round(pilot.age*1000)+' ms');
}
let last=performance.now(),credit=0,lastUI=-100;
async function frameLoop(now){
 if(failed)return;
 if(!ready){last=now;requestAnimationFrame(frameLoop);return}
 let dt=clamp((now-last)*.001,0,.1);last=now;
 if(prime||commands.length){await processCommands();dirty=true}
 if(!paused){
  credit+=dt*Number($('rate').value);
  while(credit>=1/60&&!paused&&!commands.length&&!failed){
   await step();credit-=1/60;
  }
 }
 const old=opt.explode;opt.explode=approach(old,explode?1:0,dt*2);
 if(!paused||dirty||opt.explode!==old){
  const ratio=view.w/view.h;
  const params={...opt,laser:opt.laser&&pilot.age<=.32,zoom:opt.zoom*max(1,.97/ratio)};
  render(view,sim,params);screen2.putImageData(mainBuffer,0,0);annotate();
  if(now-lastUI>60||dirty){mapDraw();readings();lastUI=now}
  dirty=false;
 }
 requestAnimationFrame(frameLoop);
}
requestAnimationFrame(frameLoop);
