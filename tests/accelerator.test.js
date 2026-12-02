import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p} from '../index.js';
import {createCompilerPopulation} from '../examples/compiler-population-fixture.js';
test('ACC-01/02/04: private geometry cache and reusable workspace preserve packed JS native state',()=>{
 const {state,options}=createCompilerPopulation(1),o={...options,islands:false,exactSleep:false,kernel:'nucleus'};
 const a=p.step(state,o),b=p.step(state,{...o,accelerator:true,profile:true});
 assert.deepEqual(b.state,a.state);assert.deepEqual(b.report.constraints,a.report.constraints);assert.equal(b.report.workUJ,a.report.workUJ);
 assert.ok(b.report.execution.every(x=>x.accelerator.axisHits>0&&x.accelerator.packedSamples===x.nucleus.substeps));
 assert.ok(b.report.execution.every(x=>Object.values(x.profile).every(n=>Number.isFinite(n)&&n>=0)));
 assert.throws(()=>p.step(state,{...o,kernel:'reference',accelerator:true}),/accelerator options/);
});
