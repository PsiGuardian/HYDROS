import test from 'node:test';
import assert from 'node:assert/strict';
import {hybridWorldPort as p,persistentWorldPort as old} from '../index.js';
const b=(id,positionM,extra={})=>({id,positionM,fixed:false,massKg:1,velocityMps:[0,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.01},friction:0,restitution:1,...extra});
const box=(id,pos,halfM,extra={})=>b(id,pos,{shape:{kind:'box',halfM},...extra});
const near=(x,y,t)=>assert.ok(Math.abs(x-y)<=t,x+' != '+y);
test('hybrid: thin obstacle at high velocity, linear TOI drives common constraint solver',()=>{
 const s=p.create({gravityMps2:[0,0,0],bodies:[b('a',[-1,0,0],{velocityMps:[100,0,0]}),box('w',[0,0,0],[.001,1,1],{fixed:true})]});
 const snap=JSON.stringify(s),r=p.step(s,{durationS:.02,iterations:32,skinM:1e-5});assert.ok(r.report.impactCandidates>0);near(r.state.bodies[0].velocityMps[0],-100,1e-6);near(r.state.bodies[0].positionM[0],-1.022,1e-4);near(r.report.closureJ,0,1e-7);assert.equal(JSON.stringify(s),snap);assert.deepEqual(r,p.step(s,{durationS:.02,iterations:32,skinM:1e-5}));
});
test('hybrid: accelerated fall onto thin floor cannot cross it',()=>{
 const s=p.create({gravityMps2:[0,-10,0],bodies:[b('a',[0,.2,0],{velocityMps:[0,-2,0],restitution:0}),box('floor',[0,0,0],[1,.002,1],{fixed:true,restitution:0})]});
 const r=p.step(s,{durationS:.15,skinM:1e-4,iterations:32});assert.ok(r.report.boundedPairs>0);assert.ok(r.report.actualSteps>1);near(r.state.bodies[0].positionM[1],.012,1e-4);assert.ok(r.report.peakDepthM<1e-4);near(r.report.closureJ,0,1e-7);
});
test('hybrid: rotating cuboid and loaded multiple persistent contacts',()=>{
 const floor=box('floor',[0,-.5,0],[3,.5,3],{fixed:true,friction:.5,restitution:0});
 const a=box('a',[0,.5,0],[.5,.5,.5],{friction:.5,restitution:0}),c=box('b',[0,1.5,0],[.5,.5,.5],{friction:.5,restitution:0});
 let s=p.create({gravityMps2:[0,-9.81,0],bodies:[floor,a,c]});let matches=0;
 for(let i=0;i<8;i++){const o=p.step(s,{durationS:.005,skinM:.001,iterations:32});matches+=o.report.warmMatches;assert.ok(o.report.maxFrictionExcessNs<1e-10);s=o.state;}
 assert.ok(matches>0);near(s.bodies[2].positionM[1],1.5,.005);
 const spin=p.create({gravityMps2:[0,0,0],bodies:[box('r',[0,0,0],[.2,.3,.4],{angularMomentum:[0,0,.1]})]});
 const o=p.step(spin,{durationS:.1});assert.ok(o.report.actualSteps>1);assert.ok(Math.abs(o.state.bodies[0].orientation[3])>.01);
});
test('hybrid: rotational sweep detects tip contact against thin obstacle',()=>{
 const a=box('a',[0,0,0],[.5,.05,.05],{angularMomentum:[0,0,.1],restitution:0}),wall=box('w',[0,.3,0],[1,.005,1],{fixed:true,restitution:0});
 const s=p.create({gravityMps2:[0,0,0],bodies:[a,wall]});
 const o=p.step(s,{durationS:.7,skinM:.0001,iterations:48});assert.ok(o.report.boundedPairs>0);assert.ok(o.report.points>0);assert.ok(o.report.peakDepthM<.0002);
});
test('hybrid: bounded refusal is atomic; previous checkpoint contract remains',()=>{
 const s=p.create({gravityMps2:[0,-10,0],bodies:[b('a',[0,.2,0]),box('floor',[0,0,0],[1,.002,1],{fixed:true})]});const snap=JSON.stringify(s);
 assert.throws(()=>p.step(s,{durationS:.2,maxSteps:1}),/step cap/);assert.equal(JSON.stringify(s),snap);
 assert.equal(old.create({gravityMps2:[0,0,0],bodies:[]}).version,2);
});
