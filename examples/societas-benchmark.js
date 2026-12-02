import {performance} from 'node:perf_hooks';
import {societasPort as soc} from '../index.js';
import {createSocietasFixture} from './societas-fixture.js';
const mode=process.argv[2]??'short',goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
function run(count,spacing){
 let s=createSocietasFixture({count,spacing}),samples=0,workUJ=0,contacts=0,closure=0,momentum=0,localMomentum=0,reason=null;
 const start=performance.now(),opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 try{while(s.members.every(m=>m.controller.mode!=='stalled')&&Math.min(...s.members.map(m=>m.controller.event.completedSteps))<goal&&samples<Math.min(goal*160+600,500000)&&performance.now()-start<1800000){
 const o=soc.step(s,opts);s=o.state;samples++;workUJ+=o.report.workUJ;contacts+=o.report.contacts.length;closure=Math.max(closure,Math.abs(o.report.closureJ));momentum=Math.max(momentum,Math.hypot(...o.report.momentumResidualKgMps));localMomentum=Math.max(localMomentum,...o.report.members.map(m=>Math.hypot(...m.receipt.momentumResidualKgMps)));
 }}catch(e){reason=String(e);}
 if(workUJ!==s.world.actuators.reduce((n,a)=>n+a.spentUJ,0)||closure>1e-7||momentum>1e-7||localMomentum>1e-7)throw Error('shared ledger audit');
 console.log(JSON.stringify({name:'shared',count,spacing,goal,samples,steps:s.members.map(m=>m.controller.event.completedSteps),modes:s.members.map(m=>m.controller.mode),workUJ,contacts,closure,momentum,localMomentum,elapsedMs:performance.now()-start,reason:reason??s.members.find(m=>m.controller.mode==='stalled')?.controller.reason??null}));
}
if(mode==='short'){run(2,1.6);run(2,.76);run(4,1.6);}else run(2,1.6);
