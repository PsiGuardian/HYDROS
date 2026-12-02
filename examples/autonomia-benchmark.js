import {performance} from 'node:perf_hooks';
import {autonomiaPort as a,stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from './articulatio-fixture.js';
const mode=process.argv[2]??'short',goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
const base={aequilibrium:{stanceYawScale:.25},cohaerentia:{minIterations:32,maxIterations:64,warningFraction:.1,pathGain:.5,recoveryFraction:.75,anticipationS:.12}};
const equilibrium={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
function run(name,config,options){
 let s=createArticulatioFixture(config),memory=null,samples=0,workUJ=0,reason=null,maxLateral=0,closure=0,momentum=0;
 const start=performance.now(),origin=st.observe(s).direction.centreOfMassM[0],horizons={};
 try{while(s.event.completedSteps<goal&&s.mode!=='stalled'&&samples<Math.min(goal*160+600,500000)&&performance.now()-start<1800000){
 const o=a.step(s,{equilibrium,...options},memory);memory=o.memory;s=o.state;samples++;workUJ+=o.receipt.workUJ;
 if(o.decision.horizon)horizons[o.decision.horizon]=(horizons[o.decision.horizon]??0)+1;
 maxLateral=Math.max(maxLateral,Math.abs(o.receipt.direction.lateralOffsetM));closure=Math.max(closure,Math.abs(o.receipt.solver.closureJ));momentum=Math.max(momentum,Math.hypot(...o.receipt.momentumResidualKgMps));
 }}catch(e){reason=String(e);}
 if(workUJ!==s.event.mechanics.actuators[0].spentUJ||closure>1e-7||momentum>1e-7)throw Error('live ledger audit');
 if(memory&&memory.shadowSolves>(options.initialCredits??14)+Math.floor(Math.max(0,samples-1)/(options.refillEveryTicks??4)))throw Error('compute ledger audit');
 const forward=st.observe(s).direction.centreOfMassM[0]-origin;
 console.log(JSON.stringify({name,goal,steps:s.event.completedSteps,samples,workUJ,forward,joulesPerMetre:forward>0?workUJ/1e6/forward:null,maxLateral,closure,momentum,plans:memory?.plans??0,applied:memory?.applied??0,switches:memory?.switches??0,shadowSolves:memory?.shadowSolves??0,credits:memory?.credits??0,horizons,elapsedMs:performance.now()-start,reason:reason??s.reason??(s.event.completedSteps<goal?'campaign cap':null),completed:s.event.completedSteps===goal}));
}
if(mode==='short'){run('reactive-reference',base,{creditCap:0,initialCredits:0});run('autonomous',base,{});run('higher-budget',base,{refillEveryTicks:1});run('perturbed-reference',{...base,perturbationMps:.04},{creditCap:0,initialCredits:0});run('perturbed-autonomous',{...base,perturbationMps:.04},{});}
else run('autonomous',base,{});
