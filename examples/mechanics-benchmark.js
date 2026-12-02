import {HydrosMechanics} from '../index.js';
import {performance} from 'node:perf_hooks';
import {mkdirSync,writeFileSync} from 'node:fs';
const config={nodes:[{position:[0,0,0],mass:1,fixed:true},{position:[1,0,0],mass:2,displacement:[.01,0,0]}],bars:[{a:0,b:1,young:200,area:1}]};
const oscillator=[];
for(const dt of [.02,.01,.005,.0025]){
 const h=new HydrosMechanics(config);let maxResidual=0,maxDisplacementError=0;const start=performance.now();
 for(let i=0;i<Math.round(10/dt);i++){const r=h.step(dt).report;maxResidual=Math.max(maxResidual,Math.abs(r.energy.residual));maxDisplacementError=Math.max(maxDisplacementError,Math.abs(r.nodes[1].displacement[0]-.01*Math.cos(10*r.time)));}
 oscillator.push({dt,steps:h.report().steps,maxResidual,maxRelativeEnergyError:maxResidual/.01,maxDisplacementError,elapsedMs:performance.now()-start});
}
const chain=[];
for(const n of [16,64,256]){
 const h=new HydrosMechanics({nodes:Array.from({length:n},(_,i)=>({position:[i,0,0],mass:1,fixed:i===0,displacement:i===n-1?[.01,0,0]:[0,0,0]})),bars:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,young:100,area:1}))});
 let maxResidual=0;const start=performance.now();for(let i=0;i<500;i++)maxResidual=Math.max(maxResidual,Math.abs(h.step(.01).report.energy.residual));const elapsedMs=performance.now()-start;chain.push({nodes:n,bars:n-1,steps:h.report().steps,elapsedMs,maxResidual,maxRelativeEnergyError:maxResidual/h.report().energy.initial,maxAbsStrain:h.report().maxAbsStrain});
}
const result={runtime:process.version,platform:process.platform,arch:process.arch,oscillator,chain};const dest=process.argv[2]??'results/mechanics';mkdirSync(dest,{recursive:true});writeFileSync(`${dest}/benchmark.json`,JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result,null,2));
