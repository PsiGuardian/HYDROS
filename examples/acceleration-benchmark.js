import {HydrosStructure as Reference} from '../reference/structure-0.6.0.js';
import {HydrosStructure as Fast} from '../structure.js';
import {StructureEnsemble} from '../structure-ensemble.js';
import assert from 'node:assert/strict';
import {performance} from 'node:perf_hooks';
import {mkdirSync,writeFileSync} from 'node:fs';
import {cpus} from 'node:os';
const config=(n,motion)=>({nodes:Array.from({length:n},(_,i)=>({position:[i,0,0],mass:1,fixed:i===0,displacement:i===n-1&&motion?[0,.1,0]:[0,0,0]})),bars:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,young:100,area:1})),hinges:Array.from({length:n-2},(_,i)=>({a:i,b:i+1,c:i+2,rigidity:3})),maxStep:.005});
const median=a=>[...a].sort((a,b)=>a-b)[Math.floor(a.length/2)];
const rows=[];
function run(C,c,mode){const w=new C(c);const t=performance.now();for(let i=0;i<50;i++)mode==='advance'?w.advance(.01):w.step(.01);const report=w.report();return {ms:performance.now()-t,snapshot:w.snapshot(),report};}
for(const motion of [true,false])for(const n of [16,64,256,512]){
 const c=config(n,motion);const baseline=[],fast=[],advance=[];
 for(let i=0;i<4;i++){
  const a=run(Reference,c,'step'),b=run(Fast,c,'step'),d=run(Fast,c,'advance');
  for(const z of [b,d]){assert.deepEqual(z.snapshot,a.snapshot);assert.deepEqual(z.report,a.report)}
  if(i){baseline.push(a.ms);fast.push(b.ms);advance.push(d.ms)}
 }
 const base=median(baseline),f=median(fast),ad=median(advance);rows.push({motion,n,steps:150,referenceMs:base,optimizedMs:f,advanceMs:ad,fullReportSpeedup:base/f,deferredReportSpeedup:base/ad,exact:true,raw:{baseline,fast,advance}});
}
const c=config(512,false);const long=[];for(const C of [Reference,Fast]){const w=new C(c),t=performance.now();const report=w.step(4);long.push({ms:performance.now()-t,report,snapshot:w.snapshot()})}assert.deepEqual(long[0].snapshot,long[1].snapshot);assert.deepEqual(long[0].report,long[1].report);
const count=1024, ec=config(16,true), ensemble=new StructureEnsemble();
const setup=performance.now();ensemble.create('0',ec);for(let i=1;i<count;i++)ensemble.fork(String(i),'0');const sharedSetupMs=performance.now()-setup;
const tSetup=performance.now(), independent=Array.from({length:count},()=>new Fast(ec)),independentSetupMs=performance.now()-tSetup;
const tInd=performance.now();for(const w of independent)w.advance(.2);const independentMs=performance.now()-tInd;
const tShared=performance.now();ensemble.advanceAll(.2);const sharedMs=performance.now()-tShared;
const tExpand=performance.now(), expanded=Array.from({length:count},(_,i)=>ensemble.report(String(i))),sharedExpandMs=performance.now()-tExpand;
const tRead=performance.now(),actual=independent.map(w=>w.report()),independentExpandMs=performance.now()-tRead;
for(let i=0;i<count;i++){assert.deepEqual(expanded[i],actual[i]);assert.deepEqual(ensemble.instanceSnapshot(String(i)),independent[i].snapshot())}
const sharing={count,nodes:16,duration:.2,distinctStates:ensemble.summary().distinctStates,independentSetupMs,sharedSetupMs,independentMs,sharedMs,computeSpeedup:independentMs/sharedMs,sharedExpandMs,independentExpandMs,withReportsSpeedup:(independentMs+independentExpandMs)/(sharedMs+sharedExpandMs),exact:true};
const result={sharing,runtime:process.version,cpu:cpus()[0]?.model,method:'3 measured paired runs, median; 1 warmup per case; 50 calls of .01 s, final full report. advance omits intermediate full reports.',rows,longStationary:{duration:4,steps:long[0].report.steps,referenceMs:long[0].ms,optimizedMs:long[1].ms,speedup:long[0].ms/long[1].ms,exact:true}};mkdirSync('results/acceleration',{recursive:true});writeFileSync('results/acceleration/benchmark.json',JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result,null,2));
