import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {installNucleusWasm,cinematicaPort as p,compareEfficientiaStates} from '../index.js';
import {createCompilerPopulation} from '../examples/compiler-population-fixture.js';
for(const [mode,file] of [['nucleus-wasm','scalar'],['nucleus-simd','simd']])installNucleusWasm(mode,readFileSync(new URL('../.nucleus-build/'+file+'.wasm',import.meta.url)));
test('NUC-05/06: whole native iterative WASM kernels agree with packed JS',()=>{
 for(const n of [1,2,4]){const {state,options}=createCompilerPopulation(n),o={...options,islands:false,exactSleep:false,kernel:'nucleus'},a=p.step(state,o);
  for(const kernel of ['nucleus-wasm','nucleus-simd']){const b=p.step(state,{...o,kernel}),e=compareEfficientiaStates(a.state,b.state);
   assert.ok(e.positionM<1e-9&&e.velocityMps<1e-8&&e.orientationRad<1e-8&&e.angularMomentumKgM2ps<1e-8&&e.actuatorDebitUJ<=2&&e.discreteAgreement,JSON.stringify(e));
   assert.ok(Math.abs(b.report.closureJ)<1e-8);assert.equal(b.report.workUJ,b.state.actuators.reduce((n,a)=>n+a.spentUJ,0));
  }
 }
});

import {createNucleusWorkerPool} from '../nucleus-node.js';
test('NUC-07: worker islands preserve serial native state and do not share mobile endpoints',()=>{
 const pool=createNucleusWorkerPool({workers:2,mode:'nucleus-wasm',wasmBytes:readFileSync(new URL('../.nucleus-build/scalar.wasm',import.meta.url))});
 try{const {state,options}=createCompilerPopulation(2),o={...options,islands:false,exactSleep:false},a=p.step(state,{...o,kernel:'nucleus-wasm'}),b=p.step(state,{...o,kernel:'nucleus-parallel'});
  assert.deepEqual(b.state,a.state);assert.equal(b.report.workUJ,a.report.workUJ);assert.ok(b.report.execution.some(e=>e.nucleus.workerBatches>=2));assert.ok(b.report.execution.every(e=>e.nucleus.parallelIslands===2*e.nucleus.substeps&&e.nucleus.workerBatches===2*e.nucleus.substeps));
 }finally{pool.close();}
});

test('ACC-02/03/04: direct WASM memory and compiled swept/current AABB scan preserve native result',()=>{
 for(const kernel of ['nucleus-wasm','nucleus-simd'])for(const n of [1,2,4]){
  const {state,options}=createCompilerPopulation(n),o={...options,islands:false,exactSleep:false,kernel},a=p.step(state,o),b=p.step(state,{...o,accelerator:true,profile:true});
  assert.deepEqual(b.state,a.state);assert.deepEqual(b.report.constraints,a.report.constraints);assert.equal(b.report.work,a.report.work);assert.equal(b.report.workUJ,a.report.workUJ);
  assert.ok(b.report.execution.every(x=>x.accelerator.compiledScans===2*x.nucleus.substeps&&x.accelerator.compiledFlights===x.nucleus.substeps&&x.accelerator.directBytes>0&&x.accelerator.workspaceAllocations===0));
 }
});
