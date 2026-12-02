import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p,scalarDot3,wasmDot3Kernel,packDirectionalJacobian} from '../index.js';
import {createStabilitasFixture} from '../examples/stabilitas-fixture.js';
const strip=o=>{const x=structuredClone(o);delete x.report.execution;return x;};
test('CMP-02/07: native f64 directional Jacobian and wasm ordered dot product',()=>{
 assert.deepEqual(Array.from(packDirectionalJacobian([1,0,0],[0,1,0],[0,0,1])),[-0,-0,-1,-0,1,-0,0,0,1,1,0,0]);
 const wasm=wasmDot3Kernel();let seed=17;const rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return (seed/4294967296-.5)*1000;};
 for(let i=0;i<1000;i++){const a=[rand(),rand(),rand()],b=[rand(),rand(),rand()];assert.equal(wasm(...a,...b),scalarDot3(a,b));assert.equal(scalarDot3(a,b),a.reduce((s,x,k)=>s+x*b[k],0));}
});
test('CMP-01/03/05/07: compact scratch and directional mass cache preserve native articulated step',()=>{
 const s=createStabilitasFixture().event.mechanics,o={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,compiled:true,islands:true,exactSleep:true,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
 const a=p.step(s,o);for(const kernel of ['scalar','wasm']){const b=p.step(s,{...o,kernel});assert.deepEqual(strip(b),strip(a));assert.ok(b.report.execution.some(e=>e.compilation.compiledDirectionalRows>0));}
});

const z=[0,0,0],body=(id,pos,extra={})=>({id,positionM:pos,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.125},friction:0,restitution:0,...extra});
test('CMP-04: bounded joint warm guesses preserve momentum, accounting and replay',()=>{
 let s=p.create({gravityMps2:[0,0,0],bodies:[body('a',z,{velocityMps:[-.1,0,0]}),body('b',[.25,0,0])],actuators:[{body:'a',maxForceN:100,maxTorqueNm:10,workUJ:1e6}]});
 s=p.attachJoint(s,{ownerBody:'a',id:'j',a:'a',b:'b',kind:'ball',contactIndex:0,maxForceN:100,maxTorqueNm:10,maxGapM:.01});
 const opts={durationS:.004,actuationSteps:4,iterations:32,skinM:.001,kernel:'scalar',jointWarm:true,wrenches:[{body:'a',forceN:[-1,0,0],torqueNm:z}]};
 const o=p.step(s,opts);assert.deepEqual(o,p.step(structuredClone(s),opts));assert.ok(o.report.execution.some(e=>e.jointWarm.accepted>0));assert.ok(o.report.execution.every(e=>e.jointWarm.energyChangeJ<=0));assert.ok(Math.abs(o.state.bodies.reduce((n,b)=>n+b.velocityMps[0],0)+.104)<1e-10);assert.ok(Math.abs(o.report.closureJ)<1e-10);
});
test('CMP-06: measured residual gate skips converged loaded contact and rejects invalid settings',()=>{
 const s=p.create({gravityMps2:[0,-10,0],bodies:[body('floor',[0,-.125,0],{fixed:true,shape:{kind:'box',halfM:[2,.125,2]}}),body('a',[0,.125,0])],actuators:[]});
 const opts={durationS:.004,iterations:48,skinM:.001,kernel:'scalar',islands:true},tol={minIterations:2,linearMps:1e-8,angularRadps:1e-8,frictionImpulseNs:1e-8};
 const a=p.step(s,opts),b=p.step(s,{...opts,residual:tol});assert.deepEqual(a.state,b.state);assert.ok(b.report.execution.some(e=>e.residual.stoppedIslands>0));assert.ok(b.report.execution.every(e=>e.residual.maxAcceptedLinearMps<=tol.linearMps));assert.ok(b.report.work<a.report.work);assert.throws(()=>p.step(s,{...opts,residual:{...tol,minIterations:99}}),/residual options/);
});

import {createCompilerPopulation} from '../examples/compiler-population-fixture.js';
test('CMP-08: multi-chain native population and independent funding agree across exact kernels',()=>{
 const {state,options}=createCompilerPopulation(2),a=p.step(state,options);
 for(const kernel of ['scalar','wasm']){const b=p.step(state,{...options,kernel});assert.deepEqual(strip(b),strip(a));assert.equal(b.state.actuators.reduce((n,x)=>n+x.spentUJ,0),b.report.workUJ);}
 assert.throws(()=>createCompilerPopulation(9),/cap/);
});
