import test from 'node:test';
import assert from 'node:assert/strict';
import {evaluateRollingMotion,evaluateRollingForce,evaluateRollingInterval} from '../kinematics.js';
import {loadCapability} from '../plugin.js';
const wheel={areaM2:.025,allowablePressurePa:800000,friction:1.2,radiusM:.34,inertiaKgM2:1.2,rollingCoefficient:.02,driven:true,braked:true};
const base={massKg:1500,gradeLong:0,gradeCross:0,halfWheelbaseM:1.3,halfTrackM:.8,cgHeightM:.6,cgLongM:0,cgCrossM:0,wheels:Array.from({length:4},()=>({...wheel})),initialSpeedMps:0,speedMps:8,durationS:4,direction:1};
const near=(a,b)=>assert.ok(Math.abs(a-b)<=1e-8*Math.max(1,Math.abs(b)),`${a} != ${b}`);
test('constant acceleration preserves force, pitch moment and translational plus spin work',()=>{
 for(const direction of [-1,1])for(const gradeLong of [-.15,0,.15])for(const gradeCross of [-.1,0,.1])for(const [initialSpeedMps,speedMps] of [[0,8],[8,0],[4,4]]){
 const b={...base,direction,gradeLong,gradeCross,initialSpeedMps,speedMps},r=evaluateRollingMotion(b);assert.ok(r.accepted);const {normalN,downhillLongN,centerOfPressureM}=r.loads;
 const a=direction*(speedMps-initialSpeedMps)/b.durationS,spin=b.wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM,0);
 near(r.loads.wheels.reduce((s,w)=>s+w.normalN,0),normalN);near((centerOfPressureM[0]-b.cgLongM)*normalN,-b.cgHeightM*(b.massKg*a-downhillLongN)-spin*a);
 near(r.deltaKineticJ,.5*(b.massKg+b.wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM**2,0))*(speedMps**2-initialSpeedMps**2));near(r.residualJ,0);near(r.distanceM,(speedMps+initialSpeedMps)*b.durationS/2);
 }});
test('braking transfers load forward and acceleration rearward; reverse changes signs',()=>{
 const accel=evaluateRollingMotion(base),brake=evaluateRollingMotion({...base,initialSpeedMps:8,speedMps:0}),reverse=evaluateRollingMotion({...base,direction:-1});
 assert.ok(accel.loads.wheels[0].normalN<accel.loads.wheels[2].normalN);assert.ok(brake.loads.wheels[0].normalN>brake.loads.wheels[2].normalN);near(reverse.loads.wheels[0].normalN,accel.loads.wheels[2].normalN);assert.ok(brake.brakeLossJ>0);assert.equal(brake.driveWorkJ,0);assert.equal(brake.speedMps,0);
});
test('forward force agrees with inverse model including asymmetric rolling coefficients',()=>{
 for(const direction of [-1,1])for(const gradeLong of [-.1,0,.1])for(const [initialSpeedMps,speedMps] of [[1,5],[5,1],[4,4]]){
 const b={...base,direction,gradeLong,gradeCross:.07,cgLongM:.12,cgCrossM:.15,initialSpeedMps,speedMps,wheels:base.wheels.map((w,i)=>({...w,rollingCoefficient:.01*(i+1)}))};
 const r=evaluateRollingMotion(b),f=evaluateRollingForce({...b,requestedEffortN:r.effortN});assert.ok(r.accepted&&f.accepted);near(f.speedMps,speedMps);near(f.effortN,r.effortN);near(f.residualJ,0);near(f.remainingS,0);
 }});
test('force braking stops exactly without reversing or inventing a stationary hold',()=>{
 const r=evaluateRollingForce({...base,initialSpeedMps:5,durationS:10,requestedEffortN:-2000});assert.ok(r.accepted&&r.stopped);assert.equal(r.speedMps,0);near(r.durationS+r.remainingS,10);assert.ok(r.remainingS>0);near(r.distanceM,5*r.durationS/2);near(r.residualJ,0);
 assert.equal(evaluateRollingForce({...base,requestedEffortN:0}).reason,'stationary-hold-unmodeled');
});
test('no support, excessive effort and unpowered wheels refuse',()=>{
 assert.equal(evaluateRollingMotion({...base,cgHeightM:4,durationS:1}).reason,'support-polygon');assert.equal(evaluateRollingForce({...base,requestedEffortN:15000,wheels:base.wheels.map(w=>({...w,friction:.2}))}).reason,'traction');
 assert.equal(evaluateRollingMotion({...base,wheels:base.wheels.map(w=>({...w,driven:false}))}).reason,'traction');
 assert.equal(evaluateRollingMotion({...base,initialSpeedMps:8,speedMps:0,wheels:base.wheels.map(w=>({...w,braked:false}))}).reason,'traction');
});
test('uniform motion agrees with historical interval and both plugin handles',async()=>{
 const a=evaluateRollingInterval({...base,distanceM:20,speedMps:5}),b=evaluateRollingMotion({...base,initialSpeedMps:5,speedMps:5});assert.deepEqual(a,b);assert.equal(await loadCapability('kinematics.evaluateRollingMotion'),evaluateRollingMotion);assert.equal(await loadCapability('kinematics.evaluateRollingForce'),evaluateRollingForce);
 assert.throws(()=>evaluateRollingMotion({...base,initialSpeedMps:-1}),RangeError);assert.throws(()=>evaluateRollingMotion({...base,durationS:0}),RangeError);assert.throws(()=>evaluateRollingForce({...base,requestedEffortN:Infinity}),RangeError);
});
test('coasting with no driven or braked wheels uses exactly zero effort',()=>{
 const r=evaluateRollingForce({...base,initialSpeedMps:5,durationS:1,requestedEffortN:0,wheels:base.wheels.map(w=>({...w,driven:false,braked:false}))});assert.ok(r.accepted);assert.equal(r.driveWorkJ,0);assert.equal(r.brakeLossJ,0);assert.ok(r.speedMps<5);near(r.residualJ,0);
});
