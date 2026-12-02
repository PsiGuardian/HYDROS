import {performance} from 'node:perf_hooks';
import {coexistentiaPort as coe} from '../index.js';
import {createSocietasFixture} from './societas-fixture.js';
const mode=process.argv[2]??'short',goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
function run(name,count,spacing,passive,budget){
 let s=createSocietasFixture({count,spacing}),samples=0,workUJ=0,shadows=0,accepted=0,contacts=0,closure=0,momentum=0,localMomentum=0,reason=null;
 if(passive){const c=s.members[0].controller;c.mode='stalled';c.reason='injected-controller-stop';c.event.status='stalled';}
 const start=performance.now(),opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2},globalShadowBudget:budget};
 try{while(s.members.some(m=>m.controller.mode!=='stalled'&&m.controller.event.completedSteps<goal)&&samples<Math.min(goal*160+600,500000)&&performance.now()-start<1800000){
 const o=coe.step(s,opts);s=o.state;samples++;workUJ+=o.report.workUJ;shadows+=o.report.shadowSolves;accepted+=Number(o.report.coexistentia.accepted);contacts+=o.report.contacts.length;closure=Math.max(closure,Math.abs(o.report.closureJ));momentum=Math.max(momentum,Math.hypot(...o.report.momentumResidualKgMps));localMomentum=Math.max(localMomentum,...o.report.members.map(m=>Math.hypot(...m.receipt.momentumResidualKgMps)));
 }}catch(e){reason=String(e);}
 if(workUJ!==s.world.actuators.reduce((n,a)=>n+a.spentUJ,0)||closure>1e-7||momentum>1e-7||localMomentum>1e-7||shadows>2*Math.ceil(samples/16))throw Error('shared ledger audit');
 console.log(JSON.stringify({name,count,spacing,passive,budget,goal,samples,steps:s.members.map(m=>m.controller.event.completedSteps),modes:s.members.map(m=>m.controller.mode),workUJ,shadows,accepted,contacts,closure,momentum,localMomentum,elapsedMs:performance.now()-start,reason}));
}
if(mode==='short'){run('passive-neighbour',2,1.6,true,0);run('near-reference',2,.76,false,0);run('near-predictive',2,.76,false,2);run('four-articulated',4,1.6,false,2);}else run('passive-endurance',2,1.6,true,2);
