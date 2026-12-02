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

const comparable=o=>{const x=strip(o);delete x.report.work;return x;};
const z=[0,0,0],body=(id,positionM,extra={})=>({id,positionM,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0,shape:{kind:'sphere',radiusM:.125},...extra});
test('EFF-04/05: independent loaded spheres on a shared fixed floor have exact fixed-point skips',()=>{
 const s=p.create({gravityMps2:[0,-10,0],bodies:[body('floor',[0,-.125,0],{fixed:true,shape:{kind:'box',halfM:[3,.125,3]}}),body('a',[-1,.125,0]),body('b',[1,.125,0])],actuators:[]});
 const opts={durationS:.004,actuationSteps:2,iterations:48,skinM:.001},a=p.step(s,opts),b=p.step(s,{...opts,compiled:true,islands:true,exactSleep:true});
 assert.deepEqual(comparable(a),comparable(b));assert.ok(b.report.execution.some(e=>e.islands.skippedPasses>0));assert.ok(b.report.execution.every(e=>e.islands.maxMobileBodies===1));assert.ok(b.report.work<a.report.work);
});
test('EFF-04/07: two articulated organisms on a shared floor keep identical native results',()=>{
 const m=createStabilitasFixture().event.mechanics,s=structuredClone(m),rename=id=>id==='floor'?id:'second-'+id;
 s.bodies.push(...m.bodies.filter(b=>!b.fixed).map(b=>({...structuredClone(b),id:rename(b.id),positionM:[b.positionM[0]+1,b.positionM[1],b.positionM[2]]})));
 s.joints.push(...m.joints.map(j=>({...structuredClone(j),id:rename(j.id),a:rename(j.a),b:rename(j.b),ownerBody:rename(j.ownerBody)})));
 s.actuators.push(...m.actuators.map(a=>({...a,body:rename(a.body)})));
 const opts={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
 const a=p.step(s,opts),b=p.step(s,{...opts,compiled:true,islands:true,exactSleep:true});
 assert.deepEqual(comparable(a),comparable(b));assert.ok(b.report.execution.every(e=>e.islands.maxMobileBodies===5));assert.ok(b.report.execution.every(e=>e.islands.islandsBuilt>=2));
});
test('EFF-04: mutual mobile contact joins islands; fixed endpoints alone do not',()=>{
 const s=p.create({gravityMps2:z,bodies:[body('a',[0,0,0],{velocityMps:[1,0,0]}),body('b',[.25,0,0]),body('c',[.5,0,0])],actuators:[]});
 const o={durationS:.001,iterations:48,skinM:.001};const a=p.step(s,o),b=p.step(s,{...o,islands:true,exactSleep:true});
 assert.deepEqual(comparable(a),comparable(b));assert.ok(b.report.execution.some(e=>e.islands.maxMobileBodies>=2));
});

test('EFF-02: reusable private topology plan matches native execution and rejects changed identity',()=>{
 const s=createStabilitasFixture().event.mechanics,plan=p.compileTopology(s),o={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
 const a=p.step(s,o),b=p.step(s,{...o,topology:plan});assert.deepEqual(a,b);assert.deepEqual(p.step(a.state,o),p.step(b.state,{...o,topology:plan}));
 const changed=structuredClone(s);changed.bodies.reverse();assert.throws(()=>p.step(changed,{...o,topology:plan}),/topology plan/);
 assert.throws(()=>p.step(s,{...o,topology:JSON.parse(JSON.stringify(plan))}),/topology plan/);
});
test('EFF-06: bounded endpoint refinement accepts fine step only after measured tolerance',async()=>{
 const {efficientiaPort:e}=await import('../index.js');
 const s=p.create({gravityMps2:z,bodies:[body('a',z)],actuators:[{body:'a',maxForceN:10,maxTorqueNm:1,workUJ:1000000}]});
 const opts={durationS:.04,actuationSteps:1,wrenches:[{body:'a',forceN:[1,0,0],torqueNm:z}]};
 const tol={positionM:.00015,velocityMps:1e-10,orientationRad:1e-10,angularMomentumKgM2ps:1e-10,actuatorDebitUJ:10};
 const a=e.adaptiveStep(s,opts,{maxActuationSteps:8,tolerances:tol});assert.equal(a.accepted,true);assert.equal(a.estimator.acceptedActuationSteps,8);assert.ok(a.estimator.error.positionM<=tol.positionM);assert.equal(a.state.timeS,.04);assert.equal(a.state.actuators[0].spentUJ,a.report.workUJ);
 const b=e.adaptiveStep(s,opts,{maxActuationSteps:2,tolerances:{...tol,positionM:0}});assert.equal(b.accepted,false);assert.deepEqual(b.state,s);assert.equal(b.report,null);
});

test('EFF-07: optimized STABILITAS preserves native controller decisions over consecutive samples',async()=>{
 const {stabilitasPort:st,efficientiaPort:ef}=await import('../index.js');
 const s=createStabilitasFixture(),plan=ef.compile(s.event.mechanics);let a=structuredClone(s),b=structuredClone(s);
 for(let i=0;i<8;i++){const x=st.step(a),y=st.step(b,{compiled:true,islands:true,exactSleep:true,topology:plan});assert.deepEqual(x.state,y.state);const r=structuredClone(y.receipt);delete r.solver.execution;r.solver.work=x.receipt.solver.work;assert.deepEqual(r,x.receipt);a=x.state;b=y.state;}
 assert.throws(()=>st.step(s,{durationS:1}),/execution options/);
});
