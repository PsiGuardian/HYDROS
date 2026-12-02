import {performance} from 'node:perf_hooks';
import {multitudoPort as mu} from '../index.js';
import {createSocietasFixture} from './societas-fixture.js';
const count=Number(process.argv[2]??8),samples=Number(process.argv[3]??4);
if(![4,8,16,32].includes(count)||!Number.isInteger(samples)||samples<1||samples>4096)throw Error('campaign');
const start=performance.now();
let s=createSocietasFixture({count,populationProfile:mu.profile,iterationsByMember:Array.from({length:count},(_,i)=>i%2?48:32)}),done=0,workUJ=0,closure=0,momentum=0,maxIsland=0,passes=0,skipped=0,reason=null;
const createMs=performance.now()-start,t=performance.now();
for(let i=0;i<samples;i++){
 try{const o=mu.step(s);s=o.state;done++;workUJ+=o.report.workUJ;closure=Math.max(closure,Math.abs(o.report.closureJ));momentum=Math.max(momentum,Math.hypot(...o.report.momentumResidualKgMps));for(const e of o.report.islandExecution){maxIsland=Math.max(maxIsland,e.islands.maxMobileBodies);passes+=e.islands.passes;skipped+=e.islands.localSkippedPasses??0;}}
 catch(e){reason=String(e);break;}
}
if(workUJ!==s.world.actuators.reduce((n,a)=>n+a.spentUJ,0))throw Error('population debit');
console.log(JSON.stringify({name:'multitudo',count,bodies:s.world.bodies.length,joints:s.world.joints.length,goalSamples:samples,done,physicalS:s.world.timeS,steps:s.members.map(m=>m.controller.event.completedSteps),workUJ,closure,momentum,maxIsland,passes,skipped,createMs,elapsedMs:performance.now()-t,reason,completed:done===samples}));
if(done!==samples)process.exitCode=1;
