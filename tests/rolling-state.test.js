import test from 'node:test';
import assert from 'node:assert/strict';
import {createRollingState,stepRollingState,auditRollingState} from '../rolling-state.js';
import {loadCapability} from '../plugin.js';
const wheel={areaM2:.025,allowablePressurePa:800000,friction:1.2,radiusM:.34,inertiaKgM2:1.2,rollingCoefficient:.02,driven:true,braked:true};
const config={massKg:1500,gradeLong:0,gradeCross:0,halfWheelbaseM:1.3,halfTrackM:.8,cgHeightM:.6,cgLongM:0,cgCrossM:0,wheels:Array.from({length:4},()=>({...wheel})),maxDriveN:8000,maxBrakeN:8000,maxDriveW:100000,maxBrakeW:100000};
const initial=(options={})=>createRollingState({config,workUJ:1e12,...options});
const command=(expectedRevision,requestedEffortN,durationS=2,direction=1)=>({expectedRevision,requestedEffortN,durationS,direction});
const near=(a,b)=>assert.ok(Math.abs(a-b)<=1e-8*Math.max(1,Math.abs(b)),`${a} != ${b}`);
test('native launch, coast, stop and reverse conserve work and motion across JSON restore',()=>{
 let s=initial(),before=JSON.stringify(s);const launch=stepRollingState(s,command(0,2000));assert.ok(launch.accepted);assert.equal(JSON.stringify(s),before);s=launch.state;assert.ok(s.speedMps>0&&s.positionM>0);const coast=stepRollingState(JSON.parse(JSON.stringify(s)),command(1,0));assert.ok(coast.accepted);assert.equal(coast.receipt.workUJ,0);s=coast.state;
 const brake=stepRollingState(s,command(2,-3000,10));assert.ok(brake.accepted&&brake.receipt.motion.stopped);assert.equal(brake.state.speedMps,0);assert.equal(brake.receipt.workUJ,0);assert.ok(brake.receipt.motion.remainingS>0);s=brake.state;
 const reverse=stepRollingState(s,command(3,1800,2,-1));assert.ok(reverse.accepted);s=reverse.state;assert.ok(s.speedMps<0&&s.positionM<brake.state.positionM);const a=auditRollingState(s);near(a.residualJ,0);assert.ok(Math.abs(a.workResidualUJ)<.01);assert.equal(a.workRemainingUJ+a.workSpentUJ,1e12);assert.equal(a.workSpentUJ,launch.receipt.workUJ+reverse.receipt.workUJ);
});
test('replay returns detached original receipt; conflicting and stale revisions refuse',()=>{
 const first=stepRollingState(initial(),command(0,2000)),retry=stepRollingState(first.state,command(0,2000));assert.ok(retry.retry);assert.deepEqual(retry.state,first.state);assert.deepEqual(retry.receipt,first.receipt);retry.receipt.workUJ=0;assert.notEqual(first.state.last.receipt.workUJ,0);assert.throws(()=>stepRollingState(first.state,command(0,2100)),/transaction conflict/);const second=stepRollingState(first.state,command(1,0));assert.throws(()=>stepRollingState(second.state,command(0,2000)),/revision conflict/);
});
test('insufficient energy, direction change and power/force limits leave snapshot unchanged',()=>{
 for(const [s,c,reason] of [[initial({workUJ:1}),command(0,2000),'work-budget'],[initial({initialSpeedMps:5}),command(0,2000,2,-1),'direction-change'],[initial(),command(0,9000),'actuator-force'],[initial({config:{...config,maxDriveW:1}}),command(0,2000),'actuator-power']]){const before=JSON.stringify(s),r=stepRollingState(s,c);assert.equal(r.reason,reason);assert.equal(r.receipt,null);assert.equal(JSON.stringify(s),before);assert.deepEqual(r.state,s);}
});
test('long alternating trajectory and native ABI; tampered ledger rejected',async()=>{
 let s=initial();for(let i=0;i<1000;i++){const c=command(i,i%2===0?1000:-400,.1);const r=stepRollingState(s,c);assert.ok(r.accepted,`${i} ${r.reason}`);s=r.state;}const a=auditRollingState(s);assert.ok(Math.abs(a.residualJ)<1e-6);assert.ok(Math.abs(a.workResidualUJ)<.01);const corrupted=JSON.parse(JSON.stringify(s));corrupted.budget.workUJ++;assert.throws(()=>auditRollingState(corrupted),/state/);assert.equal(await loadCapability('rolling-state.createRollingState'),createRollingState);assert.equal(await loadCapability('rolling-state.stepRollingState'),stepRollingState);assert.equal(await loadCapability('rolling-state.auditRollingState'),auditRollingState);
});
