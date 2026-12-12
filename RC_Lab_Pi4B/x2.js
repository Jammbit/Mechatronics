'use strict';
// Shared instrument profile only. The viewer and the isolated driver both
// decode sweep index 0 as forward. Positive scanner angles turn clockwise.
const X2=(()=>{
 const samplesPerSecond=3000,hz=6,count=samplesPerSecond/hz;
 return Object.freeze({
  samplesPerSecond,hz,count,step:-2*Math.PI/count,minMM:120,maxMM:8000,
  tilt:Math.PI/180,scanBytes:2*count
 });
})();
if(typeof module!=='undefined')module.exports=X2;
