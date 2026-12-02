import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p,compareEfficientiaStates} from '../index.js';
import {createCompilerPopulation} from '../examples/compiler-population-fixture.js';
const z=[0,0,0],body=(id,pos,extra={})=>({id,positionM:pos,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.125},friction:0,restitution:0,...extra});
const near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,a+' != '+b);
test('NUC-01/02/03: packed directional constraints match native reference on a bilateral chain',()=>{
 const {state,options}=createCompilerPopulation(1),o={...options,islands:false,exactSleep:false,kernel:'scalar'};
 const a=p.step(state,o),b=p.step(state,{...o,kernel:'nucleus'}),e=compareEfficientiaStates(a.state,b.state);
 assert.ok(e.positionM<1e-8&&e.velocityMps<1e-7&&e.orientationRad<1e-7&&e.angularMomentumKgM2ps<1e-7&&e.actuatorDebitUJ<=2&&e.discreteAgreement,JSON.stringify(e));
 assert.ok(b.report.execution.every(x=>x.nucleus.packedBytes>0));assert.ok(Math.abs(b.report.closureJ)<1e-8);
 assert.deepEqual(b,p.step(structuredClone(state),{...o,topology:undefined,kernel:'nucleus'}));
});
test('NUC-04: projected block joint solve reduces free relative velocity with reciprocal impulses',()=>{
 let s=p.create({gravityMps2:z,bodies:[body('a',z,{velocityMps:[-.1,.02,.03]}),body('b',[.25,0,0])],actuators:[{body:'a',maxForceN:100,maxTorqueNm:10,workUJ:1e6}]});
 s=p.attachJoint(s,{ownerBody:'a',id:'j',a:'a',b:'b',kind:'ball',contactIndex:0,maxForceN:100,maxTorqueNm:10,maxGapM:.01});
 const o=p.step(s,{durationS:.004,actuationSteps:2,iterations:32,skinM:.001,kernel:'nucleus-block'});
 for(let k=0;k<3;k++)near(o.state.bodies.reduce((n,b)=>n+b.massKg*b.velocityMps[k],0),s.bodies[0].velocityMps[k]);
 assert.ok(Math.abs(o.report.closureJ)<1e-8);assert.ok(o.report.afterJ<=o.report.beforeJ+1e-8);assert.ok(o.report.constraints.every(x=>x.joints.every(j=>j.peakForceN<=100+1e-8)));
});
test('NUCLEUS refuses unsupported execution combinations atomically',()=>{
 const {state,options}=createCompilerPopulation(1),snap=JSON.stringify(state);
 assert.throws(()=>p.step(state,{...options,kernel:'nucleus'}),/execution mode/);
 assert.equal(JSON.stringify(state),snap);
});
