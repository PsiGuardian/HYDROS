import {performance} from 'node:perf_hooks';
import {praevisioPort as p,stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from './articulatio-fixture.js';
const mode=process.argv[2]??'short',goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
const base={aequilibrium:{stanceYawScale:.25},cohaerentia:{minIterations:32,maxIterations:64,warningFraction:.1,pathGain:.5,recoveryFraction:.75,anticipationS:.12}};
const equilibrium={gain:.1,maxLinearMps:.25,maxAngularRadps:2},execution={compiled:true,equilibrium};
function run(name,config,predictive,period=16){
 let s=createArticulatioFixture(config),memory=null,plans=0,applied=0,reused=0,executions=0,samples=0,workUJ=0,reason=null,maxLateral=0,closure=0,momentum=0;
 const start=performance.now(),origin=st.observe(s).direction.centreOfMassM[0];
 try{while(s.event.completedSteps<goal&&s.mode!=='stalled'&&samples<Math.min(goal*160+600,500000)&&performance.now()-start<1800000){
 const o=predictive?p.step(s,{equilibrium,period,horizon:3},memory):st.step(s,execution);
 if(predictive){memory=o.memory;plans+=Number(o.prediction.planned);applied+=Number(o.prediction.applied);reused+=Number(o.prediction.reused??false);executions+=o.prediction.executions;}
 s=o.state;samples++;workUJ+=o.receipt.workUJ;maxLateral=Math.max(maxLateral,Math.abs(o.receipt.direction.lateralOffsetM));closure=Math.max(closure,Math.abs(o.receipt.solver.closureJ));momentum=Math.max(momentum,Math.hypot(...o.receipt.momentumResidualKgMps));
 }}catch(e){reason=String(e);}
 if(workUJ!==s.event.mechanics.actuators[0].spentUJ||closure>1e-7||momentum>1e-7)throw Error('live ledger audit');
 const forward=st.observe(s).direction.centreOfMassM[0]-origin;
 console.log(JSON.stringify({name,goal,steps:s.event.completedSteps,samples,workUJ,forward,joulesPerMetre:forward>0?workUJ/1e6/forward:null,maxLateral,closure,momentum,plans,applied,reused,executions,elapsedMs:performance.now()-start,reason:reason??s.reason??(s.event.completedSteps<goal?'campaign cap':null),completed:s.event.completedSteps===goal}));
}
if(mode==='short'){run('nominal',base,false);run('predictive',base,true);run('sparse-predictive',base,true,64);run('perturbed-reference',{...base,perturbationMps:.04},false);run('perturbed-predictive',{...base,perturbationMps:.04},true);}
else run('predictive',base,true);
