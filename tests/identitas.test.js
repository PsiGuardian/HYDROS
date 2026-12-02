import test from 'node:test';
import assert from 'node:assert/strict';
import {identitasPort as id,stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const cfg={aequilibrium:{stanceYawScale:.25}};
const opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
test('IDE: same-state paired trials, immutable world, finite admitted columns and ledger',()=>{
 const s=createArticulatioFixture(cfg),before=JSON.stringify(s),a=id.identify(s,opts);
 assert.equal(JSON.stringify(s),before);assert.deepEqual(a,id.identify(JSON.parse(before),opts));
 assert.ok(a.baseline.ok);assert.equal(a.jacobian.length,6);assert.ok(a.jacobian.every(row=>row.length===4));
 assert.ok(a.columns.some(c=>c.derivative!==null));assert.ok(a.columns.every(c=>c.derivative===null||c.derivative.every(Number.isFinite)));
 assert.ok(a.executions<=10);assert.ok(Math.abs(a.baseline.closureJ)<1e-7);
 if(a.proposal?.accepted)assert.ok(a.proposal.candidate.cost<a.baseline.cost);
 assert.deepEqual(st.step(s,opts),st.step(JSON.parse(before),opts));
});
test('IDE: bounded individual memory, separate morphology context',()=>{
 const a=id.identify(createArticulatioFixture(cfg),opts),b=id.identify(createArticulatioFixture({...cfg,massScale:1.2}),opts);
 let m=null;for(let i=0;i<20;i++)m=id.remember(m,a);
 assert.equal(m.entries.length,16);assert.notEqual(a.context,b.context);assert.throws(()=>id.remember(m,b),/memory context/);
});

test('IDE: changing steering stride does not invalidate morphology memory',()=>{
 const s=createArticulatioFixture(cfg),a=id.identify(s,opts);
 s.event.profile.strideM=.026;s.event.profile.advanceThresholdM=.026*s.config.steering.advanceFraction;
 const b=id.identify(s,opts);
 assert.equal(a.context,b.context);assert.equal(id.remember(id.remember(null,a),b).entries.length,2);
});
