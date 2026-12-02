// Reproducible endurance targets. Refusal is a reported outcome, not a pass.
import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {readFileSync} from 'node:fs';
import {cinematicaPort as p,stabilitasPort as st,installNucleusWasm,createContinuumContext} from '../index.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
import {createCompilerPopulation} from './compiler-population-fixture.js';
installNucleusWasm('nucleus-simd',readFileSync(new URL('../.nucleus-build/simd.wasm',import.meta.url)));
const physical={compiled:true,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator:true,continuum:true};
const equilibrium={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
const same=(a,b)=>{if(JSON.stringify(a)!==JSON.stringify(b))throw Error('batch differential mismatch');};
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform,equilibrium}));
for(const n of [1,2,4,8]){
 const {state,options}=createCompilerPopulation(n),opts={...options,...physical,equilibrium,continuumContext:createContinuumContext()},a=p.step(state,opts),b=p.step(state,{...opts,geometryBatch:true});same(a.state,b.state);same(a.report.constraints,b.report.constraints);
 const times=[[],[]],cpu=[0,0],count=10;
 for(let i=0;i<3;i++){p.step(state,opts);p.step(state,{...opts,geometryBatch:true});}
 for(let i=0;i<count;i++)for(const geometryBatch of (i%2?[true,false]:[false,true])){
  const j=Number(geometryBatch),t=performance.now(),c=process.cpuUsage(),out=p.step(state,{...opts,geometryBatch}),dc=process.cpuUsage(c);times[j].push(performance.now()-t);cpu[j]+=(dc.user+dc.system)/1000;same(out.state,a.state);
 }
 console.log(JSON.stringify({fixture:'batch',n,count,baseMs:times[0].reduce((a,b)=>a+b)/count,batchMs:times[1].reduce((a,b)=>a+b)/count,baseCpuMs:cpu[0]/count,batchCpuMs:cpu[1]/count,physicalMs:4,identical:true,rssBytes:process.memoryUsage().rss}));
}
function gait({target,corrected,extended=false,steering=false,geometryBatch=true,config=equilibrium,sampleS=.004,actuationSteps=2}){
 const initialUJ=extended?2e9:1e8;
 let s=createStabilitasFixture({workUJ:initialUJ,steering,sampleS,actuationSteps});
 if(extended)s.event.mechanics.bodies.find(b=>b.fixed).shape.halfM=[20,.125,20];
 const opts={...physical,geometryBatch,topology:p.compileTopology(s.event.mechanics),continuumContext:createContinuumContext(),...(corrected?{equilibrium:config}:{})};
 let samples=0,reason=null,maxAxisRad=0,maxGapM=0,maxClosureJ=0,maxMomentumResidual=0,paidUJ=0,correctionUJ=0,positiveJ=0,signedJ=0,peakForceN=0,peakTorqueNm=0;
 const t=performance.now(),cpu=process.cpuUsage(),maxSamples=target*150+600;let milestones=[],tailRepartitions=0;
 try{
  while(s.event.completedSteps<target&&s.mode!=='stalled'&&samples<maxSamples){
   const o=st.step(s,opts),r=o.receipt;s=o.state;samples++;paidUJ+=r.workUJ;
   for(const x of r.solver.execution??[])tailRepartitions+=x.sweptTailRepartitions??0;
   for(const x of r.solver.receipts)if(x.kind==='equilibrium'){correctionUJ+=x.workUJ;positiveJ+=x.positiveJ;signedJ+=x.signedJ;}
   for(const x of r.solver.constraints)for(const j of x.joints){maxAxisRad=Math.max(maxAxisRad,j.peakAxisErrorRad);maxGapM=Math.max(maxGapM,j.peakGapM);peakForceN=Math.max(peakForceN,j.peakForceN);peakTorqueNm=Math.max(peakTorqueNm,j.peakTorqueNm);}
   maxClosureJ=Math.max(maxClosureJ,Math.abs(r.solver.closureJ));maxMomentumResidual=Math.max(maxMomentumResidual,Math.hypot(...r.momentumResidualKgMps));
   if(r.transition?.completedStep&&[4,14,16,32,64,128,256].includes(s.event.completedSteps))milestones.push({steps:s.event.completedSteps,samples,physicalS:s.event.mechanics.timeS,paidUJ,correctionUJ,maxAxisRad,maxGapM});
  }
 }catch(e){reason=String(e);}
 const elapsedMs=performance.now()-t,c=process.cpuUsage(cpu);
 if(paidUJ!==s.event.mechanics.actuators[0].spentUJ)throw Error('endurance ledger mismatch');
 if(maxClosureJ>1e-7||maxMomentumResidual>1e-7)throw Error('endurance balance residual');
 const obs=st.observe(s),frames=p.observe(s.event.mechanics).joints.map(j=>({id:j.id,axisErrorRad:j.axisErrorRad,anchorGapM:j.anchorGapM,transverseGapM:j.transverseGapM,coordinate:j.displacementM,twistRad:j.angleRad}));
 const result={fixture:'gait',target,corrected,extended,steering,geometryBatch,config:corrected?config:null,sampleS,actuationSteps,initialUJ,samples,tailRepartitions,steps:s.event.completedSteps,physicalS:s.event.mechanics.timeS,elapsedMs,cpuMs:(c.user+c.system)/1000,realTimeFactor:s.event.mechanics.timeS*1000/elapsedMs,paidUJ,correctionUJ,positiveJ,signedJ,maxAxisRad,maxGapM,peakForceN,peakTorqueNm,maxClosureJ,maxMomentumResidual,mode:s.mode,phase:s.event.phase,reason:reason??s.reason??(samples>=maxSamples?'sample cap':null),completed:s.event.completedSteps===target,milestones,frames,direction:obs.direction,rssBytes:process.memoryUsage().rss};
 console.log(JSON.stringify(result));return result;
}
gait({target:16,corrected:false});
gait({target:16,corrected:true});
// Long horizon fixture has explicitly enlarged floor and a funded ledger.
// Same native joint/force/axis limits and controller direction envelope.
gait({target:64,corrected:true,extended:true,steering:true});
gait({target:256,corrected:true,extended:true,steering:true});
