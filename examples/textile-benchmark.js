import {performance} from 'node:perf_hooks';
import {relaxTextile} from '../textile.js';

// Two hanging square panels with a 10 mm initial seam gap and 5 mm of
// clearance to a tangent support. Every repetition includes topology setup.
for(const n of [12,24]){
  const positions=[],triangles=[],seams=[],pins=[],planes=[];
  for(let side=0;side<2;side++)for(let y=0;y<n;y++)for(let x=0;x<n;x++){
    const i=positions.length/3;
    positions.push(.3*x/(n-1)+side*.31,.3*y/(n-1),0);
    if(y===n-1&&(side?x===n-1:x===0))pins.push(i);
    if(side&&x===0)seams.push(i-n*n+n-1,i);
    if(x&&y)triangles.push(i-n-1,i-n,i, i-n-1,i,i-1);
    planes.push(i,0,1,0,-.005);
  }
  const input={positions,triangles,pins,seams,planes,dt:1/30,iterations:10};
  const times=[];
  let r;
  for(let i=0;i<110;i++){
    const start=performance.now();
    r=relaxTextile(input);
    if(i>=10)times.push(performance.now()-start);
  }
  times.sort((a,b)=>a-b);
  console.log(JSON.stringify({n,points:positions.length/3,triangles:triangles.length/3,
    samples:times.length,p50ms:times[49],p95ms:times[94],maxGap:r.maxGap,
    maxStrain:r.maxStrain,maxPenetration:r.maxPenetration}));
}
