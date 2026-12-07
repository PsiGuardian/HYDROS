import {spawnSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {binary64Ticks as T} from '../residuum.js';
const n=128,steps=256,dt=.125;
function trial(mode,classes,irregular=false){
 const states=Array.from({length:n},(_,i)=>M.fromUniform(1,i===64?2:1,[i%classes,0,0]));
 const cfg={states,volumesM3:Array.from({length:n},(_,i)=>irregular?[1,3,7][i%3]:1),interfaces:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:irregular?.3:1})),pressureSlopePaM3PerKg:irregular?.4:1,residualTransport:true,compactResidualBases:true,exactResidualGradients:true,adaptiveResidualArithmetic:mode!=='reference',residualCarry:mode==='carry'};
 const start=process.cpuUsage(),s=new R(cfg);let examined=0,transfers=0,subTick=0,inexact=0,float64=0,dyadic=0,integer=0;
 for(let t=0;t<steps;t++){const w=s.step(dt);examined+=w.examinedInterfaces;transfers+=w.groupedTransfers;subTick+=w.subTickInterfaces??0;inexact+=w.inexactQuotients??0;float64+=w.float64Quotients??0;dyadic+=w.dyadicQuotients??0;integer+=w.integerQuotients??0;}
 const snapshot=s.snapshot(),cpu=process.cpuUsage(start),peakRSSKiB=process.resourceUsage().maxRSS;
 // Independently audit all represented distribution weights after timing.
 const actual=new Map(),initial=new Map();
 for(const m of states){const k=m.report().meanVelocityMps[0];initial.set(k,(initial.get(k)??0n)+T(m.massKg));}
 for(const m of snapshot)if(m)for(const [b,q] of m.weights()){const k=b.moments.report().meanVelocityMps[0];actual.set(k,(actual.get(k)??0n)+q);}
 assert.deepEqual(actual,initial);assert.equal(snapshot.reduce((a,m)=>a+(m?.massTicks??0n),0n),T(129));
 const hash=createHash('sha256');for(const m of snapshot)hash.update(JSON.stringify(m?[...m.weights()].map(([b,q])=>[b.moments.report().meanVelocityMps[0],q.toString()]):[]));
 return {cpuMs:(cpu.user+cpu.system)/1000,peakRSSKiB,examined,transfers,subTick,inexact,float64,dyadic,integer,hash:hash.digest('hex'),pending:s.residualRequests().length};
}
if(process.argv[2]==='--trial')console.log(JSON.stringify(trial(process.argv[3],Number(process.argv[4]),process.argv[5]==='irregular')));
else{
 const med=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)];
 const results=[],irregular=process.argv.includes('--irregular');
 for(const classes of [1,3]){
  const modes=['reference','adaptive','carry'],samples=Object.fromEntries(modes.map(m=>[m,[]]));
  for(let i=0;i<5;i++)for(const mode of (i%2?modes.slice().reverse():modes)){
   const p=spawnSync(process.execPath,[fileURLToPath(import.meta.url),'--trial',mode,String(classes),irregular?'irregular':'uniform'],{encoding:'utf8'});
   if(p.status!==0)throw Error(p.stderr);samples[mode].push(JSON.parse(p.stdout));
  }
  for(const x of samples.adaptive)assert.equal(x.hash,samples.reference[0].hash);
  for(const mode of modes){const a=samples[mode];for(const v of a)assert.equal(v.hash,a[0].hash);results.push({classes,mode,cpuMedianMs:med(a.map(x=>x.cpuMs)),peakRSSMedianKiB:med(a.map(x=>x.peakRSSKiB)),examined:a[0].examined,transfers:a[0].transfers,subTick:a[0].subTick,inexact:a[0].inexact,float64:a[0].float64,dyadic:a[0].dyadic,integer:a[0].integer,pending:a[0].pending});}
 }
 console.log(JSON.stringify({n,steps,dt,irregular,results},null,2));
}
