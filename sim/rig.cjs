'use strict';
// Headless tests load the same physics sources as the browser. Keep all
// virtual instruments and ground truth in their own JavaScript context.
const vm=require('node:vm'),fs=require('node:fs'),path=require('node:path');
const source=['../car/x2','plant','physics'].map(name=>
 fs.readFileSync(path.join(__dirname,name+'.js'),'utf8')).join('\n');
module.exports=vm.runInNewContext(
 source+'\n;({Rig,deskAt,deskCourse,beam,rawRange})',{Uint16Array});
