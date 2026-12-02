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

function gripFixture(kind){
 const z=[0,0,0],body=(id,pos,extra={})=>({id,positionM:pos,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.125},friction:.5,restitution:0,...extra});
 let s=p.create({gravityMps2:z,bodies:[body('a',z,{velocityMps:[-.01,.02,0],angularMomentum:[.0001,.0002,0]}),body('b',[.25,0,0])],actuators:[]});
 return p.attachGrip(s,{id:'g',a:'a',b:'b',kind,contactIndices:[0],preloadN:5,friction:.5,maxForceN:10,maxTorqueNm:1,releaseDistanceM:.02,...(kind==='hinge'?{axisWorld:[1,0,0],maxAxisErrorRad:.1}:{})});
}
function checkGrip(reference,out,state){
 const dist=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]));
 for(let i=0;i<state.bodies.length;i++){assert.ok(dist(reference.state.bodies[i].velocityMps,out.state.bodies[i].velocityMps)<1e-8);assert.ok(dist(reference.state.bodies[i].angularMomentum,out.state.bodies[i].angularMomentum)<1e-8);}
 assert.deepEqual(out.state.grips,reference.state.grips);
 assert.ok(Math.abs(out.report.closureJ)<1e-8);
 assert.equal(out.report.workUJ,reference.report.workUJ);
 for(let i=0;i<out.report.constraints.length;i++){const a=reference.report.constraints[i].grips[0],b=out.report.constraints[i].grips[0];assert.ok(dist(a.impulseOnANs,b.impulseOnANs)<1e-8);assert.ok(dist(a.impulseOnBNs,b.impulseOnBNs)<1e-8);assert.ok(Math.abs(a.impulseEnergyChangeJ-b.impulseEnergyChangeJ)<1e-8);assert.ok(b.peakForceN<=2.5+1e-8);assert.equal(b.saturatedSteps,a.saturatedSteps);}
 assert.ok(out.report.execution.some(e=>e.nucleus.gripRows>0));
}

test('ACC-06: compiled native grip and angular constraints preserve reactions and measured energy',()=>{
 for(const kind of ['grip','hinge']){const s=gripFixture(kind),o={durationS:.004,actuationSteps:2,iterations:32,skinM:.001},a=p.step(s,{...o,kernel:'scalar'});for(const kernel of ['nucleus-wasm','nucleus-simd'])checkGrip(a,p.step(s,{...o,kernel,accelerator:true}),s);}
});

test('ACC-07: shared packed state uses disjoint row sets without island copies',()=>{
 const pool=createNucleusWorkerPool({workers:2,mode:'nucleus',shared:true});
 try{const {state,options}=createCompilerPopulation(2),o={...options,islands:false,exactSleep:false,accelerator:true};
 const a=p.step(state,{...o,kernel:'nucleus'}),b=p.step(state,{...o,kernel:'nucleus-parallel'});
 assert.deepEqual(b.state,a.state);assert.deepEqual(b.report.constraints,a.report.constraints);assert.equal(b.report.workUJ,a.report.workUJ);
 assert.ok(b.report.execution.some(e=>e.nucleus.workerSharedBytes>0&&e.nucleus.workerBatches>0));
 assert.ok(b.report.execution.every(e=>e.nucleus.workerCopiedBytes===0));
 const changed=structuredClone(state);changed.bodies[1].velocityMps[0]=.01;
 const c=p.step(changed,{...o,kernel:'nucleus'}),d=p.step(changed,{...o,kernel:'nucleus-parallel'});assert.deepEqual(d.state,c.state);
 }finally{pool.close();}
});

test('CON-01/02/03: compiled primitive SAT, clipped face and projection preserve native fixtures',()=>{
 for(const kernel of ['nucleus-wasm','nucleus-simd'])for(const n of [1,2,4]){
  const {state,options}=createCompilerPopulation(n),o={...options,islands:false,exactSleep:false,kernel,accelerator:true};
  const a=p.step(state,o),b=p.step(state,{...o,continuum:true});
  assert.deepEqual(b.state,a.state);assert.deepEqual(b.report.constraints,a.report.constraints);assert.equal(b.report.work,a.report.work);assert.equal(b.report.workUJ,a.report.workUJ);
  assert.ok(b.report.execution.some(x=>x.accelerator.continuum.satCalls>0&&x.accelerator.continuum.clipCalls>0&&x.accelerator.continuum.projectionCalls>0));
 }
});

test('CON-04/06: persistent context with compiled geometry preserves native repeated steps',async()=>{
 const {createContinuumContext}=await import('../index.js');
 const {state,options}=createCompilerPopulation(1),o={...options,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator:true,continuum:true},context=createContinuumContext();
 let a=state,b=structuredClone(state);for(let i=0;i<5;i++){a=p.step(a,o).state;b=p.step(b,{...o,continuumContext:context}).state;assert.deepEqual(a,b);}
});

import {createContinuumWasmPool} from '../continuum-node.js';
test('CON-07: shared SIMD linear memory, disjoint rows and native serial equality',()=>{
 const pool=createContinuumWasmPool({workers:2,wasmBytes:readFileSync(new URL('../.nucleus-build/shared.wasm',import.meta.url))});
 try{const {state,options}=createCompilerPopulation(2),o={...options,islands:false,exactSleep:false,accelerator:true};
 const a=p.step(state,{...o,kernel:'nucleus-simd'}),b=p.step(state,{...o,kernel:'nucleus-parallel'});
 assert.deepEqual(b.state,a.state);assert.deepEqual(b.report.constraints,a.report.constraints);assert.equal(b.report.workUJ,a.report.workUJ);
 assert.ok(b.report.execution.some(e=>e.nucleus.workerSharedBytes>0&&e.nucleus.workerBatches>0));
 assert.ok(b.report.execution.every(e=>e.nucleus.workerCopiedBytes===0));
 const s=structuredClone(state);s.bodies.find(b=>!b.fixed).velocityMps[0]=.01;
 assert.deepEqual(p.step(s,{...o,kernel:'nucleus-parallel'}).state,p.step(s,{...o,kernel:'nucleus-simd'}).state);
 }finally{pool.close();}
});

test('EQU-02/04: packed JS and serial WASM/SIMD correction paths agree within tolerances',()=>{
 const {state,options}=createCompilerPopulation(1),o={...options,islands:false,exactSleep:false,accelerator:true,continuum:true,equilibrium:{gain:.1,maxLinearMps:.1,maxAngularRadps:1}};
 const a=p.step(state,{...o,kernel:'nucleus'});for(const kernel of ['nucleus-wasm','nucleus-simd']){
 const b=p.step(state,{...o,kernel});const e=compareEfficientiaStates(a.state,b.state);
 assert.ok(e.positionM<1e-8&&e.velocityMps<1e-7&&e.orientationRad<1e-7&&e.angularMomentumKgM2ps<1e-7&&e.actuatorDebitUJ<=4,JSON.stringify(e));
 assert.ok(Math.abs(b.report.closureJ)<1e-8);assert.equal(b.report.workUJ,b.state.actuators.reduce((n,a)=>n+a.spentUJ,0));assert.ok(b.report.receipts.some(r=>r.kind==='equilibrium'));
 }
});
test('EQU-06: batched current box SAT preserves native result and sequential projection',()=>{
 for(const n of [1,2,4]){const {state,options}=createCompilerPopulation(n),o={...options,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator:true,continuum:true},a=p.step(state,o),b=p.step(state,{...o,geometryBatch:true});
 assert.deepEqual(b.state,a.state);assert.deepEqual(b.report.constraints,a.report.constraints);assert.equal(b.report.workUJ,a.report.workUJ);
 assert.ok(b.report.execution.some(x=>x.accelerator.continuum.batchCalls>0&&x.accelerator.continuum.batchPairs>0));
 }
});

test('PER-06: memoized joint kinetic work has exactly the same state and ledger as uncached solve',()=>{
 for(const kernel of ['nucleus','nucleus-wasm','nucleus-simd'])for(const n of [1,2]){
  const {state,options}=createCompilerPopulation(n),o={...options,islands:false,exactSleep:false,kernel,accelerator:true,continuum:true,equilibrium:{relaxationS:.012,maxLinearMps:.25,maxAngularRadps:2}};
  let a=state,b=structuredClone(state);for(let i=0;i<4;i++){const x=p.step(a,o),y=p.step(b,{...o,equilibrium:{...o.equilibrium,cacheKinetic:true}});assert.deepEqual(y.state,x.state);assert.deepEqual(y.report.receipts,x.report.receipts);assert.deepEqual(y.report.constraints,x.report.constraints);a=x.state;b=y.state;}
 }
});
