import test from 'node:test';
import assert from 'node:assert/strict';
import {evaluateSphereAerodynamics as evaluate} from '../aerodynamic-sphere.js';
const base={velocityMps:[0,0,25],windMps:[0,0,0],angularRadps:[0,20,0],radiusM:.11,densityKgM3:1.225,dragCoefficient:.25,liftSlope:1,maxLiftCoefficient:.4};
test('lift reverses with spin and is perpendicular to relative flow',()=>{
 const a=evaluate(base),b=evaluate({...base,angularRadps:[0,-20,0]});
 assert.ok(a.liftN[0]>0);assert.ok(Math.abs(a.liftN[0]+b.liftN[0])<1e-10);
 assert.equal(a.liftN[2],0);assert.ok(a.relativePowerW<0);
});
test('wind, zero speed and axial spin',()=>{
 const still=evaluate({...base,windMps:base.velocityMps});assert.deepEqual(still.forceN,[0,0,0]);
 assert.deepEqual(evaluate({...base,angularRadps:[0,0,10]}).liftN,[0,0,0]);
 assert.ok(evaluate({...base,windMps:[0,0,5]}).speedMps===20);
});
test('reject invalid parameters',()=>assert.throws(()=>evaluate({...base,radiusM:NaN}),RangeError));
