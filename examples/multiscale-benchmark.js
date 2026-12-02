import {HydrosStructure,advanceMultiscale} from '../index.js';
import {mixedIslands,fallingIsland} from '../lab/multiscale-scenarios.js';
import {performance} from 'node:perf_hooks';import {cpus} from 'node:os';import {mkdirSync,writeFileSync} from 'node:fs';import assert from 'node:assert/strict';
const median=a=>[...a].sort((a,b)=>a-b)[Math.floor(a.length/2)],rows=[];
for(const n of [16,64,512]){
 const s=new HydrosStructure(mixedIslands(n)).snapshot(),duration=.5,raw={global:[],numeric:[],hybrid:[]},out={};
 for(let k=0;k<4;k++)for(const policy of k%2?['hybrid','numeric','global']:['global','numeric','hybrid']){let t=performance.now();out[policy]=advanceMultiscale(s,duration,{policy});const ms=performance.now()-t;if(k)raw[policy].push(ms)}
 const g=out.global,h=out.hybrid,a=out.numeric;let maxPositionError=0,maxVelocityError=0,analyticError=0;for(let i=0;i<n;i++){for(let j=0;j<3;j++){maxPositionError=Math.max(maxPositionError,Math.abs(g.report.positions[i][j]-h.report.positions[i][j]));maxVelocityError=Math.max(maxVelocityError,Math.abs(g.report.velocities[i][j]-h.report.velocities[i][j]))}if(i>=3&&i%2===1)analyticError=Math.max(analyticError,Math.abs(h.report.positions[i][0]-(1+.08*Math.cos(1)+.05*Math.sin(1))))}assert.ok(analyticError<1e-12);assert.equal(g.report.mass,h.report.mass);assert.equal(g.report.mass,a.report.mass);
 const row={n,duration,ms:Object.fromEntries(Object.entries(raw).map(([k,v])=>[k,median(v)])),work:Object.fromEntries(Object.entries(out).map(([k,v])=>[k,v.work])),residual:Object.fromEntries(Object.entries(out).map(([k,v])=>[k,v.report.energy.residual])),maxPositionError,maxVelocityError,analyticError,raw};row.hybridSpeedup=row.ms.global/row.ms.hybrid;row.numericSpeedup=row.ms.global/row.ms.numeric;rows.push(row);console.log(JSON.stringify(row));
}
const s=new HydrosStructure(fallingIsland()).snapshot(),duration=1.05,fall=[];
for(const policy of ['global','numeric','hybrid']){const r=advanceMultiscale(s,duration,{policy});fall.push({policy,work:r.work,groups:r.groups,position:r.report.positions[0],velocity:r.report.velocities[0],energy:r.report.energy});}
console.log(JSON.stringify({fall}));mkdirSync('results/multiscale',{recursive:true});writeFileSync('results/multiscale/benchmark.json',JSON.stringify({runtime:process.version,cpu:cpus()[0]?.model,method:'One warmup, three paired timed repetitions, all policies include restore/partition/validation and full final snapshot/report. Local schedules and analytical vs discrete solutions differ; no bitwise equivalence asserted. Explicit contact only.',rows,fall},null,2)+'\n');
