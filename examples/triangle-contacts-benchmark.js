import {performance} from 'node:perf_hooks';
import {createTriangleContacts} from '../triangle-contacts.js';

// Two corrugated sheets share a moving triangulated support. Associations
// here are exact cell stencils known from construction, not a nearest search.
for(const [size,stride] of [[23,1],[23,2],[43,1],[43,3]]){
  const n=size*size,rest=[],triangles=[],bodyRest=[],bodyTriangles=[],bodyPairs=[],layers=[];
  const h=.018;
  for(let i=0;i<(size+1)**2;i++){
    const u=i%(size+1),v=Math.floor(i/(size+1));
    bodyRest.push(u*h,v*h,0);
    if(u&&v)bodyTriangles.push(i-size-2,i-size-1,i,i-size-2,i,i-1);
  }
  for(let i=0;i<2*n;i++){
    const u=i%size,v=Math.floor(i/size)%size,layer=i>=n?1:0;
    layers.push(layer);
    rest.push((u+.3+layer*.25)*h,(v+.3+layer*.1)*h,.003+.003*layer);
    if(u&&v)triangles.push(i-size-1,i-size,i,i-size-1,i,i-1);
    bodyPairs.push(i,2*(i%n),i,2*(i%n)+1);
  }
  const start=performance.now();
  const c=createTriangleContacts({rest,triangles,bodyRest,bodyTriangles,bodyPairs,layers,bodySide:1,stride});
  const setup=performance.now()-start;
  const previous=Float64Array.from(rest),positions=previous.slice(),mass=new Float64Array(2*n).fill(1);
  const old=Float64Array.from(bodyRest),current=old.slice(),samples=[],cpu=[];
  let peakResidual=0,truncatedSteps=0;
  for(let step=0;step<150;step++){
    old.set(current);previous.set(positions);
    for(let i=2;i<old.length;i+=3)current[i]=.008*Math.sin(10*old[i-2]+step*.06);
    for(let i=2;i<positions.length;i+=3)positions[i]=rest[i]+.008*Math.sin(10*rest[i-2]+step*.06);
    const startCPU=process.cpuUsage(),t=performance.now();
    c.updateBody(current,old);
    c.surface({positions,previous,mass});
    const elapsed=performance.now()-t,usage=process.cpuUsage(startCPU);
    if(step>=50){
      samples.push(elapsed);cpu.push((usage.user+usage.system)*.001);
      peakResidual=Math.max(peakResidual,c.report.maxResidual);
      if(c.report.truncated)truncatedSteps++;
    }
  }
  samples.sort((a,b)=>a-b);
  cpu.sort((a,b)=>a-b);
  const {tested,body,interLayer}=c.report;
  console.log({points:2*n,stride,setup,p50ms:samples[49],p95ms:samples[94],cpuP50ms:cpu[49],tested,body,interLayer,peakResidual,truncatedSteps});
}
