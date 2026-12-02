import {performance} from 'node:perf_hooks';
import {cinematicaPort as cin,stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from './articulatio-fixture.js';
const mode=process.argv[2]??'short';
const goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
function run({captureGain,transferGain,headingGain,perturbationMps,sampleS=.004}){
 let s=createArticulatioFixture({captureGain,transferGain,headingGain,perturbationMps,sampleS}),n=0,workUJ=0,closure=0,momentum=0,maxLateral=0,minAdvanceClearance=null,error=null;
 const start=performance.now(),cap=Math.min(goal*160+600,500000);
 const opts={compiled:true,topology:cin.compileTopology(s.event.mechanics)};
 try{while(s.event.completedSteps<goal&&s.mode!=='stalled'&&n<cap&&performance.now()-start<1800000){
  const o=st.step(s,opts),r=o.receipt;s=o.state;n++;workUJ+=r.workUJ;
  closure=Math.max(closure,Math.abs(r.solver.closureJ));momentum=Math.max(momentum,Math.hypot(...r.momentumResidualKgMps));maxLateral=Math.max(maxLateral,Math.abs(r.direction.lateralOffsetM));
  if(r.phase==='advance')minAdvanceClearance=minAdvanceClearance===null?r.homoeostasis.clearanceM:Math.min(minAdvanceClearance,r.homoeostasis.clearanceM);
 }}catch(e){error=String(e);}
 if(workUJ!==s.event.mechanics.actuators[0].spentUJ||closure>1e-7||momentum>1e-7)throw Error('ledger audit');
 console.log(JSON.stringify({goal,captureGain,transferGain,headingGain,perturbationMps,sampleS,steps:s.event.completedSteps,samples:n,physicalS:s.event.mechanics.timeS,elapsedMs:performance.now()-start,workUJ,closure,momentum,maxLateral,minAdvanceClearance,recoveries:s.recoveryTotal,reason:error??s.reason??(s.event.completedSteps<goal?'campaign cap':null),completed:s.event.completedSteps===goal}));
}
const active={captureGain:.5,transferGain:.2,headingGain:.5,perturbationMps:0};
if(mode==='short'){run({...active,captureGain:0,transferGain:0,headingGain:0});run(active);run({...active,perturbationMps:.04});run({...active,sampleS:.002});}
else run(active);
