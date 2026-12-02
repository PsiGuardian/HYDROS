import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as cin,parallelisPort as par} from '../index.js';
import {createNucleusWorkerPool} from '../nucleus-node.js';
import {createCompilerPopulation} from '../examples/compiler-population-fixture.js';
import {createSocietasFixture} from '../examples/societas-fixture.js';
const eq={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
test('PAR: equilibrium debits survive copied and shared worker execution',()=>{
 const {state,options}=createCompilerPopulation(2);state.populationProfile='scala-v1';
 const opts={...options,islands:false,exactSleep:false,topology:cin.compileTopology(state),equilibrium:eq,accelerator:true,kernel:'nucleus'};
 const ref=cin.step(state,opts),snap=JSON.stringify(state);
 for(const shared of [false,true]){
  const pool=createNucleusWorkerPool({workers:2,shared,timeoutMs:60000});
  try{const o=cin.step(state,{...opts,kernel:'nucleus-parallel'});
   assert.deepEqual(o.state,ref.state);assert.equal(o.report.workUJ,ref.report.workUJ);assert.deepEqual(o.report.receipts,ref.report.receipts);
   assert.ok(o.report.execution.some(x=>x.nucleus.workerBatches>0));
   assert.ok(o.report.execution.some(x=>shared?x.nucleus.workerSharedBytes>0:x.nucleus.workerCopiedBytes>0));
   assert.equal(JSON.stringify(state),snap);
  }finally{pool.close();}
 }
});
test('PAR: native shared locomotion with reusable validated topology',()=>{
 const s=createSocietasFixture({count:2,populationProfile:'scala-v1'}),topology=cin.compileTopology(s.world),snap=JSON.stringify(s);
 const ref=par.step(s,{parallel:false,equilibrium:eq,topology}),pool=createNucleusWorkerPool({workers:2,shared:true,timeoutMs:60000});
 try{const o=par.step(s,{equilibrium:eq,topology});
  assert.deepEqual(o.state,ref.state);assert.equal(o.report.workUJ,ref.report.workUJ);assert.equal(o.state.tick,1);assert.equal(JSON.stringify(s),snap);
  assert.ok(o.report.parallelis.workerBatches>0);assert.ok(o.report.parallelis.sharedBytes>0);
 }finally{pool.close();}
});
