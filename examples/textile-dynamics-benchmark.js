import {performance} from 'node:perf_hooks';
import {createTextileDynamics} from '../textile-dynamics.js';
for(const side of [32,64])for(const limited of [false,true]){
  const positions=[],triangles=[],uv=[],pins=[],planes=[];
  for(let i=0;i<side*side;i++){
    const u=i%side,v=Math.floor(i/side);
    positions.push(u*.01,v*.01,0);
    if(v===side-1)pins.push(i);
    uv.push(u,v);
    if(u&&v)triangles.push(i-side-1,i-1,i, i-side-1,i,i-side);
    planes.push(i,0,0,1,-.005);
  }
  const capsules=[.15,.1,-.04,.15,.25,-.04,.055, .38,.12,-.07,.42,.3,-.08,.085];
  const targets=new Float64Array(positions);
  const settings=limited?{maxStretch:.25,stretchIterations:3,folds:.6,maxFold:.004}:{};
  const t=performance.now();
  const cloth=createTextileDynamics({positions,triangles,uv,pins,...settings});
  const setupMs=performance.now()-t,times=[];
  let r;
  for(let i=0;i<180;i++){
    for(let k=0;k<positions.length;k+=3)targets[k]=positions[k]+.025*Math.sin(i/15);
    const start=performance.now();
    r=cloth.step({targets,planes,capsules});
    if(i>=60)times.push(performance.now()-start);
  }
  times.sort((a,b)=>a-b);
  console.log({side,limited,n:positions.length/3,setupMs,p50ms:times[59],p95ms:times[113],
    maxStretch:r.maxStretch,maxStrain:r.maxStrain,maxPenetration:r.maxPenetration,pairs:r.pairs,truncated:r.truncated});
}
