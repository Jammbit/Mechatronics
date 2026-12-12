// No packages required. Run node build.cjs from any directory.
const fs=require('node:fs'),path=require('node:path');
const get=name=>fs.readFileSync(path.join(__dirname,name),'utf8').replace(/\r\n/g,'\n');
const bundle=s=>s.split(' ').map(n=>get(n+'.js')).join('\n');

const main=bundle('../car/x2 plant physics render model scene bridge ui');
if(/<\/script>/i.test(main))throw Error('Unexpected closing script tag');
const html=get('layout.html').replace('<!--CODE-->',()=>main);
fs.writeFileSync(path.join(__dirname,'viewer.html'),html,'utf8');

