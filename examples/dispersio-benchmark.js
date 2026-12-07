import {HydrosVelocityMoments as M} from '../dispersio.js';
import assert from 'node:assert/strict';
const steps=100, trials=7, median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const scale=.999, delta=[.001,-.002,.0003];
function run(n,compact){
 const start=process.cpuUsage();let a=new Float64Array(3*n);for(let i=0;i<a.length;i++)a[i]=Math.sin(i*.071)*3;
 const setup=process.cpuUsage(start);let m;if(compact){m=M.fromSamples(a,.01);a=null;}
 const updateStart=process.cpuUsage();for(let t=0;t<steps;t++){
  if(compact)m=m.transform({scale,delta});else for(let k=0;k<a.length;k+=3){a[k]=scale*a[k]+delta[0];a[k+1]=scale*a[k+1]+delta[1];a[k+2]=scale*a[k+2]+delta[2];}
 }
 const evolve=process.cpuUsage(updateStart),r=(compact?m:M.fromSamples(a,.01)).report(),total=process.cpuUsage(start);
 const ms=x=>(x.user+x.system)/1000;return {setupMs:ms(setup),updateMs:ms(evolve),totalMs:ms(total),r};
}
const rows=[];for(const n of [10000,100000,1000000]){
 for(let i=0;i<2;i++){run(n,false);run(n,true);}const dense=[],compact=[];let maxRelativeError=0;
 for(let i=0;i<trials;i++){
  let a,b;if(i%2){b=run(n,true);a=run(n,false);}else{a=run(n,false);b=run(n,true);}dense.push(a);compact.push(b);
  for(const k of Object.keys(a.r)){const x=[a.r[k]].flat(),y=[b.r[k]].flat();x.forEach((v,j)=>{const e=Math.abs(v-y[j])/Math.max(1,Math.abs(v),Math.abs(y[j]));maxRelativeError=Math.max(e,maxRelativeError);assert.ok(e<1e-8,k);});}
 }
 const stats=xs=>Object.fromEntries(['setupMs','updateMs','totalMs'].map(k=>[k,median(xs.map(x=>x[k]))]));rows.push({samples:n,steps,dense:stats(dense),compact:stats(compact),maxRelativeError,denseVelocityValues:3*n,compactMomentValues:10});
}console.log(JSON.stringify({trials,rows},null,2));
