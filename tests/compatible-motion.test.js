import test from 'node:test';
import assert from 'node:assert/strict';
import {observeConstraintCompatibleMotion as observe,articulatedJointFrame,mixedRigidInertia,articulatedWorldPort} from '../index.js';
const z=[0,0,0],axes=[[1,0,0],[0,1,0],[0,0,1]],near=(a,b,t=1e-10)=>assert.ok(Math.abs(a-b)<=t*Math.max(1,Math.abs(b)),`${a} != ${b}`);
const body=(id,x,m=1,extra={})=>({id,fixed:false,massKg:m,positionM:[x,0,0],velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.125},friction:0,restitution:0,...extra});
const point=(direction,pointM=[0,0,0])=>({a:'a',b:'b',kind:'point',direction,pointM}),angular=direction=>({a:'a',b:'b',kind:'angular',direction});
const spin=(b,w)=>({...b,angularMomentum:mixedRigidInertia(b).worldKgM2.map(r=>r.reduce((n,x,i)=>n+x*w[i],0))});
const audit=r=>{near(r.totalKineticJ,r.compatibleKineticJ+r.incompatibleKineticJ);r.rates.forEach(x=>near(x.after,0));assert.ok(r.incompatibleKineticJ>=0);};
test('COMPATIBILITAS: analytic two-mass projection preserves tangential motion',()=>{
 const a=body('a',-.125,2,{velocityMps:[1,2,0]}),b=body('b',.125,3,{velocityMps:[-1,4,0]}),before=JSON.stringify([a,b]);
 const r=observe([a,b],[point(axes[0])]);audit(r);assert.equal(r.rank,1);assert.equal(r.accessibleDof,11);near(r.bodies[0].compatibleVelocityMps[0],-.2);near(r.bodies[1].compatibleVelocityMps[0],-.2);near(r.bodies[0].compatibleVelocityMps[1],2);near(r.bodies[1].compatibleVelocityMps[1],4);near(r.incompatibleKineticJ,2.4);near(r.bodies[0].linearImpulseNs[0],-2.4);near(r.bodies[1].linearImpulseNs[0],2.4);assert.equal(JSON.stringify([a,b]),before);
});
test('COMPATIBILITAS: redundant common-point rows and independent angular rows',()=>{
 const a=spin(body('a',-.125),[1,2,3]),b=spin(body('b',.125),[-1,-2,-3]);const rows=[...axes.map(d=>point(d)),...axes.map(angular)];const r=observe([a,b],[...rows,...rows]);audit(r);assert.equal(r.rank,6);assert.equal(r.accessibleDof,6);assert.deepEqual(r.dependentRows,[6,7,8,9,10,11]);const rev=observe([a,b],[...rows].reverse());near(r.incompatibleKineticJ,rev.incompatibleKineticJ);r.bodies.forEach((v,i)=>v.compatibleAngularRadps.forEach((x,j)=>near(x,rev.bodies[i].compatibleAngularRadps[j])));
});
test('COMPATIBILITAS: fixed support reaction and unconstrained velocity',()=>{
 const a=body('a',-.125,1,{fixed:true}),b=body('b',.125,2,{velocityMps:[3,4,0]});const r=observe([a,b],[point(axes[0])]);audit(r);assert.equal(r.accessibleDof,5);near(r.incompatibleKineticJ,9);near(r.bodies[0].linearImpulseNs[0],6);near(r.bodies[1].linearImpulseNs[0],-6);assert.deepEqual(r.bodies[0].compatibleVelocityMps,z);const free=observe([a,b],[]);audit(free);near(free.incompatibleKineticJ,0);assert.deepEqual(free.bodies[1].compatibleVelocityMps,b.velocityMps);
});
test('COMPATIBILITAS: native ball, hinge, slider interiors preserve their free modes',()=>{
 const p=articulatedWorldPort;for(const kind of ['ball','hinge','slider']){
  const a=body('a',0),b=body('b',.25);const s=p.attach(p.create({gravityMps2:z,bodies:[a,b]}),{id:'j',a:'a',b:'b',kind,contactIndex:0,axisWorld:axes[0],min:-.2,max:.2,limitTolerance:.005,maxAxisErrorRad:.1,maxGapM:.01,maxForceN:100,maxTorqueNm:10,maxMotorEffort:0,workUJ:0});
  const f=articulatedJointFrame(...s.bodies,s.joints[0]),rows=[...(kind==='slider'?axes.slice(1):axes).map(d=>point(d,f.pointM)),...(kind==='ball'?[]:kind==='hinge'?axes.slice(1):axes).map(angular)];
  const free=kind==='slider'?{...s.bodies[1],velocityMps:[.5,0,0]}:spin(s.bodies[1],[1,0,0]);const r=observe([s.bodies[0],free],rows);audit(r);assert.equal(r.rank,kind==='ball'?3:5);near(r.incompatibleKineticJ,0);assert.ok(r.totalKineticJ>0);
  const blocked=observe([s.bodies[0],{...free,velocityMps:[0,.5,0]}],rows);audit(blocked);assert.ok(blocked.incompatibleKineticJ>0);
 }
});
test('COMPATIBILITAS: convex tensor, reciprocal impulse and kinetic orthogonality',()=>{
 const a=spin(body('a',-.125,4,{shape:{kind:'convex',vertices:[[0,0,0],[.2,0,0],[0,.3,0],[0,0,.4]],triangles:[[0,2,1],[0,1,3],[0,3,2],[1,2,3]]},velocityMps:[1,2,3]}),[1,2,3]);const b=spin(body('b',.125,2,{velocityMps:[-1,3,2]}),[-1,4,0]);const r=observe([a,b],[point(axes[1],[.02,.04,.06]),angular(axes[0])]);audit(r);for(let i=0;i<3;i++)near(r.bodies[0].linearImpulseNs[i]+r.bodies[1].linearImpulseNs[i],0);const projected=[a,b].map((x,i)=>spin({...x,velocityMps:r.bodies[i].compatibleVelocityMps},r.bodies[i].compatibleAngularRadps));near(observe(projected,[point(axes[1],[.02,.04,.06]),angular(axes[0])]).incompatibleKineticJ,0);
});
test('COMPATIBILITAS: invalid and bounded requests fail without mutation',()=>{
 const bs=[body('a',0),body('b',.25)],before=JSON.stringify(bs);assert.throws(()=>observe(bs,[point([2,0,0])]),/row/);assert.throws(()=>observe(bs,[{...point(axes[0]),b:'missing'}]),/row/);assert.throws(()=>observe(bs,[{...point(axes[0]),pointM:null}]),/point/);assert.throws(()=>observe(bs,Array(65).fill(point(axes[0]))),/count/);assert.throws(()=>observe([bs[0],bs[0]],[]),/duplicate/);assert.equal(JSON.stringify(bs),before);
});
test('COMPATIBILITAS: direct effective-mass oracle over 128 independent two-body cases',()=>{
 let seed=20261208;const rand=()=>((seed=Math.imul(seed,1664525)+1013904223|0)>>>0)/4294967296;
 const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),sub=(a,b)=>a.map((x,i)=>x-b[i]);
 for(let k=0;k<128;k++){
  const a=spin(body('a',-.125,.5+5*rand(),{velocityMps:axes.map(()=>2*rand()-1)}),axes.map(()=>2*rand()-1)),b=spin(body('b',.125,.5+5*rand(),{velocityMps:axes.map(()=>2*rand()-1)}),axes.map(()=>2*rand()-1));
  const p=axes.map(()=>.1*(2*rand()-1)),d=axes.map(()=>2*rand()-1),n=d.map(x=>x/Math.hypot(...d)),r=observe([a,b],[point(n,p)]),ra=cross(sub(p,a.positionM),n),rb=cross(sub(p,b.positionM),n),ia=.4*a.massKg*.125**2,ib=.4*b.massKg*.125**2;
  const rate=dot(n,sub(b.velocityMps,a.velocityMps))+dot(rb,mixedRigidInertia(b).angularRadps)-dot(ra,mixedRigidInertia(a).angularRadps),mobility=1/a.massKg+1/b.massKg+dot(ra,ra)/ia+dot(rb,rb)/ib,lambda=-rate/mobility;
  audit(r);near(r.rates[0].before,rate);near(r.incompatibleKineticJ,.5*rate**2/mobility);r.bodies[1].linearImpulseNs.forEach((v,i)=>near(v,lambda*n[i]));r.bodies[0].angularImpulseKgM2ps.forEach((v,i)=>near(v,-lambda*ra[i]));r.bodies[1].angularImpulseKgM2ps.forEach((v,i)=>near(v,lambda*rb[i]));
 }
});
