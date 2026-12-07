import assert from 'node:assert/strict';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {binary64Ticks as encode,ticksBinary64 as decode} from '../residuum.js';
if(!process.argv[2])throw Error('Supply path to HYDROS 1.5.12');
const base=pathToFileURL(resolve(process.argv[2])+'/'),{HydrosPressureRelaxation:OldR}=await import(new URL('fluids-aequilibrium.js',base)),{HydrosVelocityMoments:OldM}=await import(new URL('dispersio.js',base)),{ticksBinary64:oldDecode}=await import(new URL('residuum.js',base));
const n=128,dt=.125,trials=7,median=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)],elapsed=s=>{const d=process.cpuUsage(s);return (d.user+d.system)/1000;};
const interfaces=Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:1})),volumesM3=Array(n).fill(1);
function run(kind,steps,candidate){
 const C=candidate?R:OldR,V=candidate?M:OldM,v=i=>[kind==='uniform'?1:kind==='three'?i%3:i,0,0];
 const states=Array.from({length:n},(_,i)=>V.fromUniform(1,1,v(i))),start=process.cpuUsage(),s=new C({volumesM3,states,interfaces,pressureSlopePaM3PerKg:1,residualTransport:true,compactResidualBases:true});s.setCell(64,V.fromUniform(1,2,v(64)));let examined=0;
 for(let t=0;t<steps;t++)examined+=s.step(dt).examinedInterfaces;
 const final=s.snapshot(),ms=elapsed(start);assert.equal(final.reduce((a,m)=>a+m.massTicks,0n),encode(129));
 const weights=final.map(m=>[...m.weights()].map(([b,q])=>[b.moments.report().meanVelocityMps[0],q]));
 return {ms,examined,weights,entries:final.reduce((a,m)=>a+m.basisCount,0),singleCells:final.filter(m=>m.basisCount===1).length};
}
const rows=[];for(const [kind,steps] of [['uniform',256],['three',64],['distinct',64]]){for(let i=0;i<2;i++){run(kind,steps,false);run(kind,steps,true);}const a=[],b=[];let last;for(let i=0;i<trials;i++){let x,y;if(i%2){y=run(kind,steps,true);x=run(kind,steps,false);}else{x=run(kind,steps,false);y=run(kind,steps,true);}assert.deepEqual(x.weights,y.weights);assert.equal(x.examined,y.examined);a.push(x.ms);b.push(y.ms);last=y;}rows.push({kind,steps,referenceMs:median(a),candidateMs:median(b),referenceTrials:a,candidateTrials:b,entries:last.entries,singleCells:last.singleCells,examined:last.examined});}
const ticks=Array.from({length:4096},(_,i)=>encode(1+i/4096)+BigInt(i));
function project(f){const start=process.cpuUsage();let total=0;for(let j=0;j<20;j++)for(const q of ticks)total+=f(q);return {ms:elapsed(start),total};}
const a=[],b=[];project(oldDecode);project(decode);for(let i=0;i<trials;i++){let x,y;if(i%2){y=project(decode);x=project(oldDecode);}else{x=project(oldDecode);y=project(decode);}assert.equal(x.total,y.total);a.push(x.ms);b.push(y.ms);}
console.log(JSON.stringify({n,dt,trials,rows,projection:{operations:ticks.length*20,referenceMs:median(a),candidateMs:median(b),referenceTrials:a,candidateTrials:b}},null,2));
