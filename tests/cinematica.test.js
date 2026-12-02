import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p} from '../index.js';
const z=[0,0,0],b=(id,pos,extra={})=>({id,positionM:pos,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.125},friction:.5,restitution:0,...extra});
const create=(bodies,gravityMps2=z)=>p.create({gravityMps2,bodies,actuators:[{body:'a',maxForceN:100,maxTorqueNm:10,workUJ:1e7}]});
const joint=(s,c)=>p.attachJoint(s,{ownerBody:'a',kind:'ball',contactIndex:0,maxForceN:100,maxTorqueNm:10,maxGapM:.01,...c});
const grip=(s,c)=>p.attachGrip(s,{kind:'grip',contactIndices:[0],preloadN:100,friction:1,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02,...c});
const near=(x,y,t=1e-8)=>assert.ok(Math.abs(x-y)<=t,x+' != '+y);
test('CIN-01/03: antagonist activation funded from common ledger with zero net torque',()=>{let s=create([b('a',z),b('b',[.25,0,0])]);s=joint(s,{id:'j',a:'a',b:'b',kind:'hinge',axisWorld:[1,0,0],min:-.2,max:.2,limitTolerance:.005,maxAxisErrorRad:.1,maxMotorEffort:1});const o=p.step(s,{durationS:.01,actuationSteps:10,contractions:[{jointId:'j',positive:.5,negative:.5,activationCostW:2}]});near(o.report.workUJ,20000);near(o.state.bodies[0].angularMomentum[0],0);near(o.state.actuators[0].spentUJ,20000);assert.equal(o.state.joints[0].remainingUJ,0);assert.deepEqual(o,p.step(JSON.parse(JSON.stringify(s)),{durationS:.01,actuationSteps:10,contractions:[{jointId:'j',positive:.5,negative:.5,activationCostW:2}]}));});
test('CIN-04: closed square of ball joints and two grips to common load share native iteration',()=>{let s=create([b('a',z,{velocityMps:[-.01,0,0]}),b('b',[.25,0,0]),b('c',[.25,.25,0]),b('d',[0,.25,0])]);s=joint(s,{id:'ab',a:'a',b:'b'});s=joint(s,{id:'ad',a:'a',b:'d'});s=grip(s,{id:'bc',a:'b',b:'c'});s=grip(s,{id:'dc',a:'d',b:'c'});const o=p.step(s,{durationS:.01,actuationSteps:10,iterations:48});near(o.state.bodies.reduce((n,b)=>n+b.velocityMps[0],0),-.01);assert.ok(o.state.bodies[2].velocityMps[0]<0);assert.ok(p.observe(o.state).grips.every(g=>g.status==='active'));assert.ok(o.report.constraints.every(x=>x.joints.length===2&&x.grips.length===2));near(o.report.closureJ,0);});
test('CIN-05: grounded contact reports reciprocal support impulse; no imposed trajectory',()=>{const floor=b('floor',[0,-.125,0],{fixed:true,shape:{kind:'box',halfM:[2,.125,2]}});const s=create([floor,b('a',[0,.125,0])],[0,-10,0]);const o=p.step(s,{durationS:.005,skinM:.001});const j=o.report.constraints.flatMap(x=>x.fixedContactReactions);assert.ok(j.length>0);near(j.reduce((n,x)=>n+x.impulseOnMobileNs[1],0),.05,1e-7);near(o.state.bodies[1].velocityMps[1],0);});
test('CIN-06: geometric support indicator detects inside and outside COM without inventing recovery',()=>{const floor=b('floor',[0,-.125,0],{fixed:true,shape:{kind:'box',halfM:[2,.125,2]}}),foot=b('a',[0,.125,0],{shape:{kind:'box',halfM:[.125,.125,.125]}}),load=b('b',[1,1,0]);const s=create([floor,foot,load],[0,-10,0]);assert.equal(p.balance(s,{bodyIds:['a'],supportIds:['floor']}).status,'inside');assert.equal(p.balance(s,{bodyIds:['a','b'],supportIds:['floor']}).status,'outside');});

test('CIN-05: asymmetric ground friction converts reciprocal slider effort into COM displacement',()=>{
 const run=friction=>{const floor=b('floor',[0,-.125,0],{fixed:true,friction:1,shape:{kind:'box',halfM:[2,.125,2]}});let s=create([floor,b('a',[0,.125,0],{friction}),b('b',[.25,.125,0],{friction:0})],[0,-10,0]);s=joint(s,{id:'j',a:'a',b:'b',kind:'slider',axisWorld:[1,0,0],min:-.02,max:.1,limitTolerance:.005,maxAxisErrorRad:.1,maxMotorEffort:2,maxGapM:.02});
 let groundX=0;for(let i=0;i<20;i++){const o=p.step(s,{durationS:.002,actuationSteps:2,iterations:48,skinM:.001,contractions:[{jointId:'j',positive:1,negative:0,activationCostW:.1}]});groundX+=o.report.constraints.flatMap(x=>x.fixedContactReactions).reduce((n,x)=>n+x.impulseOnMobileNs[0],0);s=o.state;}
 const bodies=s.bodies.filter(b=>!b.fixed);return {dx:(bodies[0].positionM[0]+bodies[1].positionM[0]-.25)/2,p:bodies.reduce((n,b)=>n+b.velocityMps[0]*b.massKg,0),groundX};};
 const free=run(0),ground=run(1);near(free.dx,0,1e-8);near(free.p,0,1e-8);near(ground.p,ground.groundX,1e-7);assert.ok(ground.dx>1e-6);assert.ok(ground.groundX>0);
});
test('CIN-06/08: grounded block dissipates horizontal perturbation without pose prescription',()=>{
 const floor=b('floor',[0,-.125,0],{fixed:true,friction:1,shape:{kind:'box',halfM:[2,.125,2]}}),foot=b('a',[0,.125,0],{friction:1,velocityMps:[.1,0,0],shape:{kind:'box',halfM:[.125,.125,.125]}});let s=create([floor,foot],[0,-10,0]);
 let loss=0;for(let i=0;i<100;i++){const o=p.step(s,{durationS:.002,iterations:48,skinM:.001});loss+=o.report.impulseChangeJ;assert.ok(Math.abs(o.report.closureJ)<1e-8);s=o.state;}
 assert.ok(Math.abs(s.bodies[1].velocityMps[0])<.01);assert.ok(s.bodies[1].positionM[0]>0);assert.ok(loss<0);assert.equal(p.balance(s,{bodyIds:['a'],supportIds:['floor']}).status,'inside');
});
test('CIN-08: repeated antagonist activation cycles reconcile ledger and preserve isolated momentum',()=>{
 let s=joint(create([b('a',z),b('b',[.25,0,0])]),{id:'j',a:'a',b:'b',kind:'hinge',axisWorld:[1,0,0],min:-.2,max:.2,limitTolerance:.005,maxAxisErrorRad:.1,maxMotorEffort:.05});let paid=0;
 for(let i=0;i<100;i++){const o=p.step(s,{durationS:.002,actuationSteps:2,iterations:32,contractions:[{jointId:'j',positive:i%4<2?.5:0,negative:i%4>=2?.5:0,activationCostW:.2}]});paid+=o.report.workUJ;assert.ok(Math.abs(o.report.closureJ)<1e-8);s=o.state;}
 assert.equal(s.actuators[0].spentUJ,paid);near(s.bodies[0].angularMomentum[0]+s.bodies[1].angularMomentum[0],0);assert.ok(p.observe(s).joints[0].anchorGapM<.001);
});

test('CIN-06: sampled antagonist feedback recovers a disturbed supported hinge without pose assignment',()=>{
 const fixed=b('base',z,{fixed:true}),mobile=b('a',[.25,0,0],{angularMomentum:[.001,0,0]});
 let s=joint(create([fixed,mobile]),{id:'j',a:'base',b:'a',kind:'hinge',axisWorld:[1,0,0],min:-.2,max:.2,limitTolerance:.005,maxAxisErrorRad:.1,maxMotorEffort:.1});
 let peak=0,paid=0;for(let i=0;i<200;i++){const f=p.feedback(s,{jointId:'j',target:0,kp:.625,kd:.125,activationCostW:.01});const o=p.step(s,{durationS:.005,actuationSteps:2,iterations:32,contractions:[f.command]});paid+=o.report.workUJ;peak=Math.max(peak,Math.abs(p.observe(o.state).joints[0].angleRad));s=o.state;}
 assert.ok(peak>.001);assert.ok(Math.abs(p.observe(s).joints[0].angleRad)<peak*.1);assert.ok(Math.abs(s.bodies[1].angularMomentum[0])<.0001);assert.ok(paid>0);assert.equal(s.actuators[0].spentUJ,paid);
});
