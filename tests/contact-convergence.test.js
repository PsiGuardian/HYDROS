import test from 'node:test';
import assert from 'node:assert/strict';
import {orientedWorldPort as p} from '../index.js';
const b=(id,positionM,extra={})=>({id,positionM,fixed:false,massKg:1,velocityMps:[0,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],shape:{kind:'box',halfM:[.5,.5,.5]},friction:.5,restitution:0,...extra});
const floor=b('floor',[0,-.5,0],{fixed:true,shape:{kind:'box',halfM:[5,.5,5]}});
test('CONTACT consolidation: coupled residuals and convergence of supported stack',()=>{
 const run=(substeps,iterations)=>{let s=p.create({gravityMps2:[0,-9.81,0],bodies:[floor,b('a',[0,.5,0]),b('b',[0,1.5,0])]});let depth=0,normal=0;for(let i=0;i<20;i++){const o=p.step(s,{durationS:.01,substeps,iterations});depth=Math.max(depth,o.report.peakDepthM);normal=Math.max(normal,o.report.maxNormalResidualMps);assert.ok(o.report.maxFrictionExcessNs<1e-10);assert.ok(Number.isFinite(o.report.maxStickResidualMps));assert.ok(Math.abs(o.report.closureJ)<1e-8);s=o.state;}return {depth,normal,s};};
 const coarse=run(1,8),fine=run(4,32);assert.ok(fine.depth<coarse.depth);assert.ok(fine.normal<coarse.normal);assert.ok(Math.abs(fine.s.bodies[2].positionM[1]-1.5)<.005);
});
