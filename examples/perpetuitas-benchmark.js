import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {readFileSync} from 'node:fs';
import {cinematicaPort as cin,stabilitasPort as st,perpetuitasEnsemblePort as ensemble,installNucleusWasm,createContinuumContext} from '../index.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
import {createCompilerPopulation} from './compiler-population-fixture.js';
installNucleusWasm('nucleus-simd',readFileSync(new URL('../.nucleus-build/simd.wasm',import.meta.url)));
const physical={compiled:true,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator:true,continuum:true};
const steering={nominalStrideM:.025,maxBiasM:.012,advanceFraction:.48,headingGainMPerRad:.08,lateralGain:.3,velocityGainS:.02};
const config={strideRateMps:.15,supportGainMPerN:.00002,supportMaxOffsetM:.001,anticipationS:.08,recoveryFraction:.85};
const eq={relaxationS:.012,maxLinearMps:.25,maxAngularRadps:2,cacheKinetic:true};
const options=(s,law=eq)=>({...physical,topology:cin.compileTopology(s.event.mechanics),continuumContext:createContinuumContext(),equilibrium:law});
const make=({variant='continuous',sampleS=.004,perturbed=false}={})=>{
 let s=createStabilitasFixture({workUJ:5e10,steering:variant==='legacy'?true:steering,perpetuitas:variant==='legacy'?null:variant==='stride-only'?{...config,supportGainMPerN:0,anticipationS:0}:config,sampleS});
 // Explicit finite floor and budget; actual hard direction and joint caps unchanged.
 s.event.mechanics.bodies.find(b=>b.fixed).shape.halfM=[100,.125,100];
 if(perturbed)for(const b of s.event.mechanics.bodies.filter(b=>!b.fixed))b.velocityMps[2]+=.04;
 return s;
};
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform,steering,config,eq}));
function gait(target,variant='continuous',sampleS=.004,perturbed=false,law=eq){
 let s=make({variant,sampleS,perturbed}),opts=options(s,law),samples=0,reason=null,maxAxis=0,maxGap=0,maxLateral=0,maxHeading=0,paidUJ=0,correctionUJ=0,closure=0,momentum=0,recoveries=0;const marks=[];
 const t=performance.now(),cpu=process.cpuUsage();
 try{
  while(s.event.completedSteps<target&&s.mode!=='stalled'&&samples<target*160+600){
   const o=st.step(s,opts),r=o.receipt;s=o.state;samples++;paidUJ+=r.workUJ;
   for(const q of r.solver.receipts)if(q.kind==='equilibrium')correctionUJ+=q.workUJ;
   for(const c of r.solver.constraints)for(const j of c.joints){maxAxis=Math.max(maxAxis,j.peakAxisErrorRad);maxGap=Math.max(maxGap,j.peakGapM);}
   maxLateral=Math.max(maxLateral,Math.abs(r.direction.lateralOffsetM));maxHeading=Math.max(maxHeading,Math.abs(r.direction.headingRad??Math.PI));closure=Math.max(closure,Math.abs(r.solver.closureJ));momentum=Math.max(momentum,Math.hypot(...r.momentumResidualKgMps));if(r.transition?.to==='recovering')recoveries++;
   if(r.transition?.completedStep&&[16,64,256,1024,4096].includes(s.event.completedSteps))marks.push({steps:s.event.completedSteps,samples,timeS:s.event.mechanics.timeS,maxLateral,maxAxis,paidUJ});
  }
 }catch(e){reason=String(e);}
 const elapsedMs=performance.now()-t,c=process.cpuUsage(cpu);
 if(paidUJ!==s.event.mechanics.actuators[0].spentUJ||closure>1e-7||momentum>1e-7)throw Error('gait audit');
 const result={fixture:'gait',target,variant,sampleS,perturbed,law,samples,steps:s.event.completedSteps,physicalS:s.event.mechanics.timeS,elapsedMs,cpuMs:(c.user+c.system)/1000,realTimeFactor:s.event.mechanics.timeS*1000/elapsedMs,paidUJ,correctionUJ,maxAxis,maxGap,maxLateral,maxHeading,closure,momentum,recoveries,reason:reason??s.reason??(samples>=target*160+600?'sample cap':null),direction:st.observe(s).direction,completed:s.event.completedSteps===target,marks,rssBytes:process.memoryUsage().rss};console.log(JSON.stringify(result));return result;
}
const mode=process.argv[2]??'short';
if(mode==='short'){
 for(const n of [1,2,4,8]){
  const {state,options}=createCompilerPopulation(n),base={...options,...physical,equilibrium:{...eq,cacheKinetic:false}},fast={...base,equilibrium:eq};const a=cin.step(state,base),b=cin.step(state,fast);
  if(JSON.stringify(a.state)!==JSON.stringify(b.state)||JSON.stringify(a.report.receipts)!==JSON.stringify(b.report.receipts))throw Error('cache differential');
  const times=[[],[]],count=10;for(let i=0;i<3;i++){cin.step(state,base);cin.step(state,fast);}
  for(let i=0;i<count;i++)for(const j of (i%2?[1,0]:[0,1])){const t=performance.now();cin.step(state,j?fast:base);times[j].push(performance.now()-t);}
  console.log(JSON.stringify({fixture:'cache',n,baseMs:times[0].reduce((a,b)=>a+b)/count,cachedMs:times[1].reduce((a,b)=>a+b)/count,physicalMs:4,identical:true}));
 }
 gait(16,'legacy');gait(16,'continuous');gait(16,'continuous',.002);gait(16,'continuous',.004,true);
 let s=ensemble.create(Array.from({length:2},(_,i)=>({id:'o'+i,state:make({perturbed:i===1})}))),exec=s.members.map(m=>options(m.state)),samples=0,reason=null,paidUJ=0;const t=performance.now();
 try{while(s.members.every(m=>m.state.mode!=='stalled')&&s.members.some(m=>m.state.event.completedSteps<16)&&samples<3000){const o=ensemble.step(s,exec);s=o.state;samples++;paidUJ+=o.report.workUJ;}}catch(e){reason=String(e);}
 if(paidUJ!==s.members.reduce((a,m)=>a+m.state.event.mechanics.actuators[0].spentUJ,0))throw Error('ensemble ledger');
 console.log(JSON.stringify({fixture:'ensemble',model:s.model,members:s.members.map(m=>({id:m.id,steps:m.state.event.completedSteps,mode:m.state.mode,reason:m.state.reason})),samples,physicalS:s.timeS,elapsedMs:performance.now()-t,paidUJ,reason}));
}else if(mode.startsWith('ablate-')){
 const k=mode.slice(7),gain={gain:.1,maxLinearMps:.25,maxAngularRadps:2,cacheKinetic:true};
 if(k==='legacy-gain')gait(256,'legacy',.004,false,gain);
 else if(k==='continuous-gain')gait(256,'continuous',.004,false,gain);
 else if(k==='stride-gain')gait(256,'stride-only',.004,false,gain);
 else if(k==='stride-time')gait(256,'stride-only');
 else throw Error('ablation');
}else{
 const target=Number(mode);if(![256,1024,4096].includes(target))throw Error('target');
 gait(target,'continuous');
}
