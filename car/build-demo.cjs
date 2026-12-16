'use strict';
// Generate a single double-clickable page for Pi installations without Node.
// Use classic scripts so it also works on file:// with the network disabled.
const fs=require('node:fs'),path=require('node:path');
const read=name=>fs.readFileSync(path.join(__dirname,name),'utf8').replace(/\r\n/g,'\n');
const filename='Car Monitor Demo.html';

function build(){
 const sources=['x2','geometry','planner','fusion','controller','index','monitor/demo','monitor/feed'];
 const modules=sources.map(name=>{
  const source=read(name+'.js');
  return 'load("'+path.basename(name)+'.js",function(module,require){\n'+source+'\n});';
 }).join('\n');
 const demo=`(()=>{
 const modules=new Map();
 function load(name,init){
  const module={exports:{}};
  init(module,id=>{
   const key=id.split('/').pop();
   if(!modules.has(key))throw Error('Missing offline module '+id);
   return modules.get(key);
  });
  modules.set(name,module.exports);
 }
 ${modules}
 const demo=modules.get('demo.js').createDemo();
 window.offlineDemo=modules.get('feed.js').createFeed(demo.car,true);
 demo.step();
 setInterval(demo.step,1000/60);
})();`;
 const scripts=[demo,read('monitor/map.js'),read('monitor/display.js')];
 if(scripts.some(s=>/<\/script/i.test(s)))throw Error('Unexpected closing script tag');
 return read('monitor/index.html')
  .replace('<link rel="stylesheet" href="/screen.css">',()=>'<style>\n'+read('monitor/screen.css')+'</style>')
  .replace(/ *<script src="\/(map|display)\.js" defer><\/script>\n/g,'')
  .replace('</body>',()=>scripts.map(s=>'<script>\n'+s+'\n</script>\n').join('')+'</body>');
}

if(require.main===module)fs.writeFileSync(path.join(__dirname,filename),build());
module.exports={build,filename};
