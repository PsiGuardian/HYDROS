import test from 'node:test';
import assert from 'node:assert/strict';
import {contactWorldPort as p} from '../index.js';
const body=(id,positionM,extra={})=>({id,positionM,massKg:1,fixed:false,velocityMps:[0,0,0],angularRadps:[0,0,0],shape:{kind:'sphere',radiusM:.5},friction:.6,restitution:0,...extra});
const box=(id,positionM,halfM,extra={})=>body(id,positionM,{shape:{kind:'box',halfM},...extra});
const near=(x,y,t=1e-8)=>assert.ok(Math.abs(x-y)<=t*Math.max(1,Math.abs(y)),x+' != '+y);
test('CONTACT world: sparse broadphase and deterministic exhaustive AABB reference',()=>{
 const bs=Array.from({length:200},(_,i)=>body('b'+i,[i*3,0,0]));assert.equal(p.candidates(bs).pairs.length,0);assert.ok(p.candidates(bs).checks<400);
 let seed=5;const r=()=>{seed=seed*48271%2147483647;return seed/2147483647;};
 const random=Array.from({length:100},(_,i)=>body('r'+i,[r()*10,r()*10,r()*10]));const expected=[];
 for(let i=0;i<random.length;i++)for(let j=i+1;j<random.length;j++)if(random[i].positionM.every((x,k)=>Math.abs(x-random[j].positionM[k])<=1))expected.push([i,j]);
 assert.deepEqual(p.candidates(random).pairs,expected);
});
test('CONTACT world: exact free fall and detached replay',()=>{
 const s=p.create({gravityMps2:[0,-10,0],bodies:[body('a',[0,10,0])]});const before=JSON.stringify(s);
 const a=p.step(s,{durationS:.2,substeps:20});near(a.state.bodies[0].positionM[1],9.8);near(a.state.bodies[0].velocityMps[1],-2);near(a.report.energyResidualJ,0);assert.equal(JSON.stringify(s),before);assert.deepEqual(a,p.step(s,{durationS:.2,substeps:20}));
});
test('CONTACT world: box stack on fixed support, bounded penetration and energy audit',()=>{
 let s=p.create({gravityMps2:[0,-9.81,0],bodies:[box('floor',[0,-.5,0],[4,.5,4],{fixed:true}),box('a',[0,.5,0],[.5,.5,.5]),box('b',[0,1.5,0],[.5,.5,.5])]});
 for(let i=0;i<100;i++){const o=p.step(s,{durationS:.01,substeps:2,iterations:32});near(o.report.energyResidualJ,0,1e-7);s=o.state;}
 near(s.bodies[1].positionM[1],.5,.01);near(s.bodies[2].positionM[1],1.5,.01);assert.ok(Math.abs(s.bodies[2].velocityMps[1])<.01);
});
test('CONTACT world: sliding box dissipates horizontal motion; no fabricated rotation',()=>{
 let s=p.create({gravityMps2:[0,-10,0],bodies:[box('floor',[0,-.5,0],[4,.5,4],{fixed:true}),box('a',[0,.5,0],[.5,.5,.5],{velocityMps:[1,0,0]})]});
 for(let i=0;i<30;i++)s=p.step(s,{durationS:.01,substeps:2}).state;
 assert.ok(Math.abs(s.bodies[1].velocityMps[0])<.01);assert.deepEqual(s.bodies[1].angularRadps,[0,0,0]);
});
test('CONTACT world: sphere-plane proxy impact and spin',()=>{
 const s=p.create({gravityMps2:[0,0,0],bodies:[box('floor',[0,-.5,0],[4,.5,4],{fixed:true}),body('a',[0,.5,0],{velocityMps:[1,-1,0]})]});
 const o=p.step(s,{durationS:.005});assert.ok(o.state.bodies[1].angularRadps[2]<0);near(o.report.energyResidualJ,0);
});
test('CONTACT world: guard and malformed inputs fail without mutation',()=>{
 const s=p.create({gravityMps2:[0,0,0],bodies:[body('a',[0,0,0],{velocityMps:[100,0,0]})]});const b=JSON.stringify(s);
 assert.throws(()=>p.step(s,{durationS:1}),/travel guard/);assert.equal(JSON.stringify(s),b);
 assert.throws(()=>p.create({gravityMps2:[0,0,0],bodies:[body('a',[0,0,0]),body('a',[2,0,0])]}),/duplicate/);
 assert.throws(()=>p.create({gravityMps2:[0,0,0],bodies:[box('a',[0,0,0],[1,1,1],{angularRadps:[1,0,0]})]}),/rotation/);
});
