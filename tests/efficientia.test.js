import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p,convexContactPort as g} from '../index.js';
import {createStabilitasFixture} from '../examples/stabilitas-fixture.js';
const strip=o=>{const x=structuredClone(o);delete x.report.execution;return x;};
test('EFF-01/03: compiled primitive frames preserve the complete native step and expose profiling',()=>{
 const s=createStabilitasFixture().event.mechanics,options={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
 const a=p.step(s,options),b=p.step(s,{...options,compiled:true,profile:true});
 assert.deepEqual(strip(b),a);assert.ok(b.report.execution.some(x=>x.compilation.primitiveFrameHits>100));for(const e of b.report.execution){assert.ok(e.compilation.primitiveFrameMisses>0);assert.ok(Object.values(e.profile).every(x=>Number.isFinite(x)&&x>=0));}
 const changed=structuredClone(s);changed.bodies.find(b=>b.id==='pelvis').massKg=3;assert.deepEqual(strip(p.step(changed,{...options,compiled:true})),p.step(changed,options));
});
test('EFF-03: cache does not change convex collision behavior or retain geometry across transactions',()=>{
 const z=[0,0,0],b=(id,x,shape)=>({id,positionM:[x,0,0],massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:.5,restitution:0,shape});
 const vertices=[[0,0,0],[.2,0,0],[0,.2,0],[0,0,.2]],triangles=[[0,2,1],[0,1,3],[0,3,2],[1,2,3]],shape=g.createShape(vertices,triangles);
 const s=p.create({gravityMps2:z,bodies:[b('a',0,shape),b('b',1,{kind:'sphere',radiusM:.1})],actuators:[]});
 const o={durationS:.004,actuationSteps:2};assert.deepEqual(strip(p.step(s,{...o,compiled:true})),p.step(s,o));
});
