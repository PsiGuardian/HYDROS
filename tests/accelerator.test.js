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

test('ACC-06: point and angular grips compile with native energy and cap witnesses',()=>{
 for(const kind of ['grip','hinge']){const s=gripFixture(kind),o={durationS:.004,actuationSteps:2,iterations:32,skinM:.001},a=p.step(s,{...o,kernel:'scalar'}),b=p.step(s,{...o,kernel:'nucleus',accelerator:true});checkGrip(a,b,s);assert.throws(()=>p.step(s,{...o,kernel:'nucleus'}),/active grips unsupported/);}
});

test('CON-04/05: private persistent primitive cache preserves state and invalidates on changed mass/shape',async()=>{
 const {createContinuumContext}=await import('../index.js');
 const context=createContinuumContext(),{state,options}=createCompilerPopulation(1),o={...options,islands:false,exactSleep:false,kernel:'nucleus',accelerator:true,continuum:true};
 const a=p.step(state,o),b=p.step(state,{...o,continuumContext:context});assert.deepEqual(a.state,b.state);
 const again=p.step(state,{...o,continuumContext:context});assert.deepEqual(again.state,a.state);
 assert.ok(again.report.execution.some(x=>x.accelerator.continuum.persistentInertiaHits>0));
 const s=structuredClone(state);s.bodies.find(b=>!b.fixed).massKg*=1.1;
 const changed=p.step(s,{...o,continuumContext:context});assert.deepEqual(changed.state,p.step(s,o).state);
 assert.ok(changed.report.execution.some(x=>x.accelerator.continuum.inertiaInvalidations>0));
 assert.throws(()=>p.step(state,{...o,continuumContext:{version:1}}),/continuum context/);
});
