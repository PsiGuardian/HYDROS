import test from 'node:test';
import assert from 'node:assert/strict';
import {exposureAt} from '../perturbatio.js';
test('ORG-08: representationally coincident origins do not lose an emitted pulse; real positive distance remains causal',()=>{
 const s={mechanics:{timeS:0},genesis:{perturbatioPolicy:{propagationMps:100,maxPhaseDelaySamples:2}},perturbations:{pulses:[{id:'p',originM:[.1,.5,0],radiusM:.2,amplitudePPM:1000000,durationMs:1000,issuedTimeS:0}]}};
 const origin=exposureAt(s,[.1,.5,0]);
 assert.equal(origin.exposurePPM,1000000);assert.deepEqual(exposureAt(s,[.1,.5,Number.EPSILON/8]),origin);
 assert.equal(exposureAt(s,[.1,.5,1e-10]).exposurePPM,0);
 assert.equal(exposureAt(s,[.1,.5,.001]).exposurePPM,0);
});
