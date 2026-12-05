import test from 'node:test';
import assert from 'node:assert/strict';
import {loadCapability} from '../plugin.js';
const frame=await loadCapability('contact.buildContactFrame');
const evaluate=await loadCapability('contact.evaluateOrientedContact');
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const near=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<=tol,`${a} != ${b}`);
const unit=a=>a.map(x=>x/Math.hypot(...a));
const sample={normal:[0,1,0],heading:[0,0,1],leverM:[.8,-.4,1.3],velocityMps:[2,3,4],angularRadps:[.1,.2,-.3],normalN:3000,longitudinalN:500,lateralN:200,friction:.8};
test('horizontal identity, signs, moment and normal/tangent components',()=>{
 const r=evaluate(sample);assert.deepEqual(r.frame.normal,[0,1,0]);assert.deepEqual(r.frame.forward,[0,0,1]);assert.deepEqual(r.frame.lateral,[1,0,0]);assert.deepEqual(r.forceN,[200,3000,500]);assert.deepEqual(r.momentNm,[-4100,-140,2480]);near(r.powerW,r.contactPowerW);assert.ok(r.withinFrictionCone);
});
test('slope, crossfall and steering: orthonormal, right handed, power duality and load cone',()=>{
 for(const a of [-.15,0,.15])for(const b of [-.1,0,.1])for(const yaw of [-.5,0,.5]){
  const normal=unit([-a,1,-b]),heading=[Math.sin(yaw),0,Math.cos(yaw)],input={...sample,normal,heading};const before=JSON.stringify(input),r=evaluate(input),{forward,lateral}=r.frame;
  for(const d of [r.frame.normal,forward,lateral])near(Math.hypot(...d),1);
  near(dot(normal,forward),0);near(dot(normal,lateral),0);near(dot(forward,lateral),0);
  near(dot(r.forceN,normal),sample.normalN);near(dot(r.forceN,forward),sample.longitudinalN);near(dot(r.forceN,lateral),sample.lateralN);near(r.powerResidualW,0,1e-8);assert.ok(r.withinFrictionCone);assert.equal(JSON.stringify(input),before);
 }
});
test('zero normal and excessive tangential demand are not silently clipped',()=>{
 const r=evaluate({...sample,normalN:0});assert.equal(r.withinFrictionCone,false);assert.equal(r.limitN,0);assert.deepEqual(r.forceN,[200,0,500]);assert.equal(evaluate({...sample,friction:0,longitudinalN:0,lateralN:0}).withinFrictionCone,true);
});
test('invalid unit directions, parallel heading, negative reaction and malformed data rejected',()=>{
 for(const input of [{normal:[0,2,0],heading:[0,0,1]},{normal:[0,1,0],heading:[0,1,0]},{normal:[0,1,0],heading:[NaN,0,1]}])assert.throws(()=>frame(input),RangeError);
 for(const input of [{normalN:-1},{friction:Infinity},{leverM:[0,0]},{velocityMps:[0,,0]}])assert.throws(()=>evaluate({...sample,...input}),RangeError);
});
