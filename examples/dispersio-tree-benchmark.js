import {HydrosVelocityOctree as T} from '../dispersio-tree.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import assert from 'node:assert/strict';
const n=64,N=n**3,steps=100,trials=5,median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const edits=Array.from({length:steps},(_,i)=>({x:i%8,y:Math.floor(i/8)%8,z:Math.floor(i/64),v:[i%5-2,i%7-3,i%3-1]}));
function run(mode){
 const start=process.cpuUsage(),tree=mode==='tree'?new T({size:n}):null,a=tree?null:new Float64Array(3*N);
 const sum=[0,0,0],raw=[0,0,0,0,0,0],pairs=[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]];
 let path=0;const report=()=>{const mean=sum.map(x=>x/N),c=raw.map((v,k)=>v-N*mean[pairs[k][0]]*mean[pairs[k][1]]),bulk=N*mean.reduce((s,x)=>s+x*x,0)/2,internal=(c[0]+c[1]+c[2])/2;return {count:N,massKg:N,meanVelocityMps:mean,momentumKgMps:sum.slice(),dispersionKgM2ps2:c,covarianceM2ps2:c.map(x=>x/N),resolvedKineticJ:bulk,unresolvedKineticJ:internal,totalKineticJ:bulk+internal,rmsDeviationMps:Math.sqrt(2*internal/N)};};
 const reports=[];for(const {x,y,z,v} of edits){if(tree){path+=tree.setVelocity(x,y,z,v);reports.push(tree.report());}else{const k=3*((z*n+y)*n+x);if(mode==='incremental'){const old=[a[k],a[k+1],a[k+2]];v.forEach((v,i)=>sum[i]+=v-old[i]);pairs.forEach(([i,j],p)=>raw[p]+=v[i]*v[j]-old[i]*old[j]);}a.set(v,k);reports.push(mode==='incremental'?report():M.fromSamples(a).report());}}
 const elapsed=process.cpuUsage(start),state=tree?tree.snapshot():a;return {ms:(elapsed.user+elapsed.system)/1000,reports,state,path,leaves:tree?.partition().blocks.length};
}
function compare(a,b){let max=0;for(let i=0;i<steps;i++)for(const k of Object.keys(a.reports[i])){const x=[a.reports[i][k]].flat(),y=[b.reports[i][k]].flat();x.forEach((v,j)=>{const e=Math.abs(v-y[j])/Math.max(1,Math.abs(v),Math.abs(y[j]));max=Math.max(max,e);assert.ok(e<1e-9,k);});}assert.deepEqual(a.state,b.state);return max;}
const modes=['scan','incremental','tree'];for(const m of modes)run(m);const times=Object.fromEntries(modes.map(m=>[m,[]]));let maxError=0,leaves,path;for(let i=0;i<trials;i++){const results={};for(const m of [...modes.slice(i%3),...modes.slice(0,i%3)]){results[m]=run(m);times[m].push(results[m].ms);}maxError=Math.max(maxError,compare(results.scan,results.tree),compare(results.incremental,results.tree));({leaves,path}=results.tree);}
console.log(JSON.stringify({size:n,cells:N,steps,trials,medianCpuMs:Object.fromEntries(modes.map(m=>[m,median(times[m])])),maxError,leaves,visitedPathNodes:path},null,2));
