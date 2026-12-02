import {performance} from 'node:perf_hooks';
import {parallelisPort as par,cinematicaPort as cin} from '../index.js';
import {createNucleusWorkerPool} from '../nucleus-node.js';
import {createSocietasFixture} from './societas-fixture.js';
const count=Number(process.argv[2]??8),samples=Number(process.argv[3]??2);
if(![4,8,16,32,64,128].includes(count)||!Number.isInteger(samples)||samples<1||samples>4096)throw Error('campaign');
const eq={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
function run(name,workers,shared){
 let s=createSocietasFixture({count,populationProfile:'scala-v1'}),done=0,workUJ=0,work=0,bytes=0,sharedBytes=0,batches=0;
 const handle=cin.compileTopology(s.world),pool=workers?createNucleusWorkerPool({workers,shared,timeoutMs:60000}):null,start=performance.now(),rssBefore=process.memoryUsage().rss;let reason=null;
 try{for(let i=0;i<samples;i++){const o=par.step(s,{parallel:!!workers,equilibrium:eq,topology:handle});s=o.state;done++;workUJ+=o.report.workUJ;const r=o.report.parallelis;work+=r.work;bytes+=r.copiedBytes;sharedBytes+=r.sharedBytes;batches+=r.workerBatches;}}catch(e){reason=String(e);}finally{pool?.close();}
 const rssAfter=process.memoryUsage().rss;
 if(workUJ!==s.world.actuators.reduce((n,a)=>n+a.spentUJ,0))throw Error('debit audit');
 console.log(JSON.stringify({name,count,samples,done,physicalS:s.world.timeS,workUJ,work,copiedBytes:bytes,sharedBytes,batches,rssBefore,rssAfter,elapsedMs:performance.now()-start,reason,completed:done===samples}));
 if(done!==samples)process.exitCode=1;
}
run('serial-packed',0,false);run('parallel-copied',2,false);run('parallel-shared',2,true);if(count<=16)run('parallel-shared-4',4,true);
