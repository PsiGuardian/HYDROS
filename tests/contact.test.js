import test from 'node:test';
import assert from 'node:assert/strict';
import {evaluateSphereContact} from '../index.js';
function contactCases(evaluate,check,throws){
 const sphere=(id,x,v,w=[0,0,0],massKg=1)=>({id,massKg,radiusM:0.5,positionM:[x,0,0],velocityMps:v,angularRadps:w});
 const p={restitution:1,friction:0,contactToleranceM:1e-9};
 const near=(a,b,tol=1e-9)=>Math.abs(a-b)<=tol*Math.max(1,Math.abs(a),Math.abs(b));
 const equalVec=(a,b)=>a.every((x,i)=>near(x,b[i]));
 const a=sphere('a',0,[1,0,0]),b=sphere('b',1,[0,0,0]);
 const snapshot=JSON.stringify([a,b,p]);
 const e=evaluate(a,b,p);
 check(e.accepted&&equalVec(e.bodies[0].velocityMps,[0,0,0])&&equalVec(e.bodies[1].velocityMps,[1,0,0]),'elastic exchange');
 check(near(e.lossJ,0)&&near(e.energyResidualJ,0),'elastic energy');
 const unequal=evaluate(a,sphere('b',1,[0,0,0],[0,0,0],3),p);
 check(near(unequal.bodies[0].velocityMps[0],-.5)&&near(unequal.bodies[1].velocityMps[0],.5),'unequal masses');
 const inelastic=evaluate(a,b,{...p,restitution:0});
 check(near(inelastic.bodies[0].velocityMps[0],.5)&&near(inelastic.lossJ,.25),'inelastic reference');
 const rough=evaluate(sphere('a',0,[1,1,0]),b,{...p,friction:.5});
 check(rough.tangentialImpulseNs>0&&rough.bodies[0].angularRadps[2]!==0,'spin transfer');
 check(equalVec(rough.before.angularKgM2ps,rough.after.angularKgM2ps),'angular balance');
 check(rough.lossJ>0&&near(rough.energyResidualJ,0),'friction energy');
 check(evaluate(a,sphere('b',2,[0,0,0]),p).reason==='separated','separated');
 check(evaluate(a,sphere('b',.9,[0,0,0]),p).reason==='overlap','overlap');
 check(evaluate(sphere('a',0,[-1,0,0]),b,p).reason==='not-approaching','separating');
 check(JSON.stringify([a,b,p])===snapshot,'detached inputs');
 check(JSON.stringify(e)===JSON.stringify(evaluate(a,b,p)),'determinism');
 throws(()=>evaluate(a,a,p));throws(()=>evaluate({...a,massKg:0},b,p));throws(()=>evaluate(a,b,{...p,friction:-1}));throws(()=>evaluate({...a,velocityMps:[NaN,0,0]},b,p));
 let seed=127;const random=()=>{seed=(seed*48271)%2147483647;return seed/2147483647;};
 for(let i=0;i<1000;i++){
   const x=sphere('a',0,[1+random()*5,random()*4-2,random()*4-2],[random(),random(),random()],.1+random()*10);
   const y=sphere('b',1,[-random()*5,random()*4-2,random()*4-2],[random(),random(),random()],.1+random()*10);
   const q={...p,restitution:random(),friction:random()};
   const r=evaluate(x,y,q);
   check(r.accepted&&r.lossJ>=0&&near(r.energyResidualJ,0,1e-8),'random energy');
   check(equalVec(r.before.momentumKgMps,r.after.momentumKgMps),'random momentum');
   check(equalVec(r.before.angularKgM2ps,r.after.angularKgM2ps),'random angular momentum');
   check(r.tangentialImpulseNs<=q.friction*r.normalImpulseNs+1e-12,'Coulomb bound');
 }
}
test('CONTACT isolated impact reference cases and deterministic conservation sweep',()=>contactCases(evaluateSphereContact,(v,m)=>assert.ok(v,m),fn=>assert.throws(fn,/HYDROS CONTACT/)));
