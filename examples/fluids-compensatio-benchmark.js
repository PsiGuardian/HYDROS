import assert from 'node:assert/strict';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {binary64Ticks as encode,ticksBinary64 as decode} from '../residuum.js';
const base=process.argv[2]?pathToFileURL(resolve(process.argv[2])+'/'):new URL('../',import.meta.url);
const {HydrosPressureRelaxation:OldR}=await import(new URL('fluids-aequilibrium.js',base));
const {HydrosVelocityMoments:OldM}=await import(new URL('dispersio.js',base));
const n=128,dt=.125,trials=5,median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const interfaces=Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:1})),volumesM3=Array(n).fill(1);
function shape(m){const r=m.report();return JSON.stringify([r.meanVelocityMps,r.covarianceM2ps2]);} // oracle only for uniform velocities in this benchmark
function audit(states){const a=new Map();for(const m of states)for(const [b,q] of m.weights()){const k=shape(b.moments);a.set(k,(a.get(k)??0n)+q);}return a;}
function run(kind,steps,compact){
 const C=compact?R:OldR,V=compact?M:OldM;
 const velocity=i=>[kind==='uniform'?1:kind==='three'?i%3:i,0,0];
 const states=Array.from({length:n},(_,i)=>V.fromUniform(1,1,velocity(i)));
 const start=process.cpuUsage(),s=new C({volumesM3,states,interfaces,pressureSlopePaM3PerKg:1,residualTransport:true,...(compact?{compactResidualBases:true}:{})});
 s.setCell(64,V.fromUniform(1,2,velocity(64)));const initial=audit(s.snapshot());let examined=0;
 for(let t=0;t<steps;t++)examined+=s.step(dt).examinedInterfaces;
 const final=s.snapshot(),d=process.cpuUsage(start),ms=(d.user+d.system)/1000;
 assert.equal(final.reduce((a,m)=>a+m.massTicks,0n),encode(129));assert.deepEqual(audit(final),initial);
 return {ms,examined,basisEntries:final.reduce((a,m)=>a+m.basisCount,0),maxBasis:Math.max(...final.map(m=>m.basisCount)),distinctBases:new Set(final.flatMap(m=>[...m.weights().keys()])).size,masses:final.map(m=>m.massTicks),energyTicks:final.map(m=>[...m.weights()].reduce((s,[b,q])=>{const v=b.moments.report().meanVelocityMps[0];return s+q*BigInt(v*v);},0n))};
}
const rows=[];for(const [kind,steps] of [['uniform',256],['three',64],['distinct',64]]){
 run(kind,steps,false);run(kind,steps,true);const a=[],b=[];let maxEnergyTicks=0n,last;
 for(let i=0;i<trials;i++){let x,y;if(i%2){y=run(kind,steps,true);x=run(kind,steps,false);}else{x=run(kind,steps,false);y=run(kind,steps,true);}assert.deepEqual(x.masses,y.masses);assert.equal(x.examined,y.examined);for(let j=0;j<n;j++){let d=x.energyTicks[j]-y.energyTicks[j];if(d<0n)d=-d;if(d>maxEnergyTicks)maxEnergyTicks=d;}a.push(x.ms);b.push(y.ms);last=[x,y].map(({masses,energyTicks,ms,...rest})=>rest);}
 rows.push({kind,steps,referenceMs:median(a),compactMs:median(b),referenceTrials:a,compactTrials:b,maxEnergyDifferenceJ:decode(maxEnergyTicks)/2,maxTwiceEnergyDifferenceTicks:String(maxEnergyTicks),reference:last[0],compact:last[1]});
}console.log(JSON.stringify({n,dt,trials,reference:base.href,rows},null,2));
