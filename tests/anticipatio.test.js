import test from 'node:test';
import assert from 'node:assert/strict';
import {certifyPredictionWindow as prediction,certifySeparationWindow as separation} from '../anticipatio.js';
import {loadCapability} from '../plugin.js';
const q={stepS:.25,maxSteps:10,positionErrorM:.125,velocityErrorMps:.5,accelerationBoundMps2:2,positionToleranceM:.625};
test('PRAEVISIO quadratic equality and strict separation',()=>{
 const r=prediction(q);assert.equal(r.lastCertifiedStep,2);assert.equal(r.firstUncertifiedStep,3);
 assert.deepEqual(r.checksAtFirstUncertifiedStep,{position:false,velocity:true});
 assert.equal(prediction({...q,strictPosition:true}).lastCertifiedStep,1);
});
test('velocity deadline can be earlier than position',()=>{
 const r=prediction({...q,velocityToleranceMps:1});assert.equal(r.lastCertifiedStep,1);
 assert.deepEqual(r.checksAtFirstUncertifiedStep,{position:true,velocity:false});
});
test('initial failures distinct from horizon exhaustion',()=>{
 assert.equal(prediction({...q,positionToleranceM:.1}).status,'initial-bound-failed');
 assert.equal(prediction({...q,velocityToleranceMps:.1}).lastCertifiedStep,null);
 assert.equal(prediction({...q,maxSteps:0}).status,'horizon-covered');
 assert.equal(prediction({...q,maxSteps:1}).firstUncertifiedStep,null);
});
test('exact elapsed time represented on dyadic grid',()=>{
 const r=prediction(q);assert.equal(BigInt(r.elapsedTimeTicks),1n<<1073n);
 assert.equal(r.timeTickExponent,-1074);
});
test('binary64 0.1 grid is not rounded before comparison',()=>{
 const r=prediction({...q,stepS:.1,maxSteps:10,positionErrorM:0,velocityErrorMps:1,accelerationBoundMps2:0,positionToleranceM:.3});
 assert.equal(r.lastCertifiedStep,2);
});
test('zero bounds preserve finite declared horizon only',()=>{
 const r=prediction({...q,maxSteps:1e9,velocityErrorMps:0,accelerationBoundMps2:0,positionToleranceM:.125});
 assert.equal(r.lastCertifiedStep,1e9);assert.equal(r.status,'horizon-covered');
});
test('subnormal and overflow-sized inputs evaluated exactly',()=>{
 const r=prediction({...q,stepS:Number.MIN_VALUE,positionErrorM:0,velocityErrorMps:1,accelerationBoundMps2:0,positionToleranceM:Number.MIN_VALUE});
 assert.equal(r.lastCertifiedStep,1);
 const big=prediction({...q,stepS:Number.MAX_VALUE,positionErrorM:0,velocityErrorMps:0,accelerationBoundMps2:Number.MAX_VALUE,positionToleranceM:Number.MAX_VALUE});
 assert.equal(big.lastCertifiedStep,0);
});
test('separation needs strictly positive remaining margin',()=>{
 const q={stepS:.25,maxSteps:10,initialClearanceLowerM:1,relativeSpeedUpperMps:1,relativeAccelerationUpperMps2:0};
 assert.equal(separation(q).lastCertifiedStep,3);
 assert.equal(separation({...q,initialClearanceLowerM:0}).lastCertifiedStep,null);
});
test('reject undeclared and invalid assumptions',()=>{
 for(const delta of [{accelerationBoundMps2:undefined},{accelerationBoundMps2:-1},{stepS:0},{stepS:Infinity},{positionErrorM:NaN},{maxSteps:1e9+1},{maxSteps:1.5}])assert.throws(()=>prediction({...q,...delta}),RangeError);
});
test('selective public plugin and root export',async()=>{
 assert.equal(await loadCapability('anticipatio.certifyPredictionWindow'),prediction);
 assert.equal(await loadCapability('anticipatio.certifySeparationWindow'),separation);
 assert.equal((await import('../index.js')).certifyPredictionWindow,prediction);
});
