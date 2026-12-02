import {performance} from 'node:perf_hooks';
import {scalaPort as sc} from '../index.js';
import {createSocietasFixture} from './societas-fixture.js';
const count=Number(process.argv[2]??4),goal=Number(process.argv[3]??2);
if(![4,8,16,32,64,128].includes(count)||!Number.isInteger(goal)||goal<1||goal>4096)throw Error('campaign');
const eq={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
function run(localIterations,equilibrium){
 const start=performance.now();let s=createSocietasFixture({count,populationProfile:sc.profile,iterationsByMember:Array.from({length:count},(_,i)=>i%2?48:32)}),memory=null;
 const createMs=performance.now()-start,t=performance.now();let rowPasses=0,work=0,workUJ=0,done=0,reason=null;
 for(let i=0;i<goal;i++){try{const o=sc.step(s,{equilibrium,localIterations},memory);s=o.state;memory=o.memory;done++;rowPasses+=o.report.scala.rowPasses;work+=o.report.scala.work;workUJ+=o.report.workUJ;}catch(e){reason=String(e);break;}}
 if(workUJ!==s.world.actuators.reduce((n,a)=>n+a.spentUJ,0))throw Error('debit audit');
 console.log(JSON.stringify({name:'scala',count,bodies:s.world.bodies.length,joints:s.world.joints.length,localIterations,equilibrium:!!equilibrium,goal,done,physicalS:s.world.timeS,rowPasses,work,workUJ,createMs,elapsedMs:performance.now()-t,reason,completed:done===goal}));
 if(done!==goal)process.exitCode=1;
}
run(true,eq);if(count<=16){run(false,eq);run(true,null);}
