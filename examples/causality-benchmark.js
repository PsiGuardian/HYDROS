import {HydrosStructure as Old} from '../reference/structure-0.6.1.js';
import {HydrosStructure as New} from '../structure.js';
import {causalChain} from '../lab/causality-scenarios.js';
import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {mkdirSync,writeFileSync} from 'node:fs';
import assert from 'node:assert/strict';
const median=a=>[...a].sort((a,b)=>a-b)[Math.floor(a.length/2)];
const rows=[];
function run(C,c,mode){const t0=performance.now(),w=new C(c),setupMs=performance.now()-t0;const t=performance.now();if(mode==='final')w.advance(.5);else for(let i=0;i<50;i++)w.step(.01);const report=w.report(),ms=performance.now()-t;return {w,ms,setupMs,report,snapshot:w.snapshot()}}
for(const scenario of ['local','islands','dense'])for(const n of [64,512])for(const mode of ['final','intermediate']){
 const c=causalChain(n,scenario),old=[],fast=[],oldSetup=[],newSetup=[];let stats,steps;
 for(let i=0;i<4;i++){let a,b;if(i%2===0){a=run(Old,c,mode);b=run(New,c,mode)}else{b=run(New,c,mode);a=run(Old,c,mode)}assert.deepEqual(a.snapshot,b.snapshot);assert.deepEqual(a.report,b.report);b.w.assert();if(i){old.push(a.ms);fast.push(b.ms);oldSetup.push(a.setupMs);newSetup.push(b.setupMs)}stats=b.w.causalReport();steps=b.report.steps}
 const w=new New(c);const total={};const collect=()=>{for(const [k,v] of Object.entries(w.causalReport().last))total[k]=(total[k]??0)+v};if(mode==='final'){w.advance(.5);collect()}else for(let i=0;i<50;i++){w.step(.01);collect()}
 rows.push({scenario,n,mode,steps,referenceMs:median(old),causalMs:median(fast),speedup:median(old)/median(fast),referenceSetupMs:median(oldSetup),causalSetupMs:median(newSetup),graph:stats.graph,counts:total,reuse:total.reusedInteractions/total.possibleInteractions,exact:true,raw:{old,fast,oldSetup,newSetup}});console.log(JSON.stringify(rows.at(-1)));
}
const result={runtime:process.version,cpu:cpus()[0]?.model,method:'One warmup, three timed paired repetitions, alternating order. 0.5 s, one advance and final report or 50 step(.01) calls plus final report, setup separate. Every final snapshot and report strict deep-equal; cold audit. Counts from separate identical runs.',rows};mkdirSync('results/causality',{recursive:true});writeFileSync('results/causality/benchmark.json',JSON.stringify(result,null,2)+'\n');
