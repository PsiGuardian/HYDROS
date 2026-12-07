import assert from 'node:assert/strict';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {binary64Ticks as encode} from '../residuum.js';
const n=128,dt=.125,trials=7,median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const mass=m=>M.fromUniform(1,m,[1,0,0]);
const cfg={volumesM3:Array(n).fill(1),states:Array.from({length:n},()=>mass(1)),interfaces:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:1})),pressureSlopePaM3PerKg:1};
function run(residualTransport,steps){
 const start=process.cpuUsage(),s=new R({...cfg,residualTransport});s.setCell(64,mass(2));let examined=0;
 for(let t=0;t<steps;t++)examined+=s.step(dt).examinedInterfaces;
 const states=s.snapshot(),d=process.cpuUsage(start),ms=(d.user+d.system)/1000;
 if(residualTransport)assert.equal(states.reduce((a,m)=>a+m.massTicks,0n),encode(129));
 return {ms,examined,projectedMass:states.map(m=>m.massKg),basisEntries:residualTransport?states.reduce((a,m)=>a+m.basisCount,0):null,maxBasis:residualTransport?Math.max(...states.map(m=>m.basisCount)):null,residualCells:residualTransport?states.filter(m=>m.massTicks!==encode(m.massKg)).length:null};
}
run(false,12);run(true,12);const scan=[],exact=[];let maxDiff=0;
for(let i=0;i<trials;i++){let a,b;if(i%2){b=run(true,12);a=run(false,12);}else{a=run(false,12);b=run(true,12);}scan.push(a.ms);exact.push(b.ms);maxDiff=Math.max(maxDiff,...a.projectedMass.map((v,j)=>Math.abs(v-b.projectedMass[j])));}
const long=run(true,256);delete long.projectedMass;
console.log(JSON.stringify({n,dt,trials,steps:12,medianCpuMs:{standard:median(scan),residual:median(exact)},maxProjectedMassDifferenceKg:maxDiff,long:{steps:256,...long}},null,2));
