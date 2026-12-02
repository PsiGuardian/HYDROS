import test from 'node:test';
import assert from 'node:assert/strict';
import {partitionFaceWithinRoundoff} from '../differentiatio.js';
const box=(z,x=0)=>({shape:{kind:'box',halfM:[.05,.05,.0125]},orientation:[1,0,0,0],positionM:[x,.5,z]});
test('PHY-02: face roundoff witness accepts only representational coincidence, not a resolved gap or edge contact',()=>{
 assert.ok(partitionFaceWithinRoundoff(box(-.01250000000000001),box(.0125)));
 assert.equal(partitionFaceWithinRoundoff(box(-.0125-1e-10),box(.0125)),false);
 assert.equal(partitionFaceWithinRoundoff(box(-.0125),box(.0125,.1)),false);
 assert.equal(partitionFaceWithinRoundoff(box(-.0125),box(.0125,.2)),false);
});
