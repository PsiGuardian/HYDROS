import {performance} from 'node:perf_hooks';
import {identitasPort as id,stabilitasPort as st,cinematicaPort as cin} from '../index.js';
import {createArticulatioFixture} from './articulatio-fixture.js';
const mode=process.argv[2]??'short',goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
const base={aequilibrium:{stanceYawScale:.25},cohaerentia:{minIterations:32,maxIterations:64,warningFraction:.1,pathGain:.5,recoveryFraction:.75,anticipationS:.12}};
const equilibrium={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
function run(name,config){
 let s=createArticulatioFixture(config),memory=null,last=-1,probes=0,accepted=0,columns=0,executions=0,labMs=0,samples=0,workUJ=0,reason=null;
 const start=performance.now(),opts={equilibrium,compiled:true,topology:cin.compileTopology(s.event.mechanics)};
 try{while(s.event.completedSteps<goal&&s.mode!=='stalled'&&samples<Math.min(goal*160+600,500000)&&performance.now()-start<1800000){
  if(s.mode==='gait'&&s.event.completedSteps%8===0&&s.event.completedSteps!==last){
   last=s.event.completedSteps;const before=JSON.stringify(s),t=performance.now(),r=id.identify(s,{equilibrium});labMs+=performance.now()-t;
   if(before!==JSON.stringify(s))throw Error('lab modified live world');
   memory=id.remember(memory,r);probes++;executions+=r.executions;columns+=r.columns.filter(c=>c.derivative!==null).length;accepted+=Number(r.proposal?.accepted??false);
  }
  const o=st.step(s,opts);s=o.state;samples++;workUJ+=o.receipt.workUJ;
 }}catch(e){reason=String(e);}
 if(workUJ!==s.event.mechanics.actuators[0].spentUJ)throw Error('live ledger audit');
 console.log(JSON.stringify({name,goal,steps:s.event.completedSteps,samples,workUJ,probes,executions,columns,accepted,labMs,elapsedMs:performance.now()-start,memoryEntries:memory?.entries.length??0,reason:reason??s.reason??(s.event.completedSteps<goal?'campaign cap':null),completed:s.event.completedSteps===goal,model:'shadow identification; live controller unchanged'}));
}
if(mode==='short'){run('nominal',base);run('heavy',{...base,massScale:1.2});run('low-friction',{...base,floorFriction:.6});}
else run('nominal',base);
