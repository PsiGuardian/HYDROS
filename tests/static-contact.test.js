import test from 'node:test';
import assert from 'node:assert/strict';
import {loadCapability} from '../plugin.js';
const solve=await loadCapability('contact.solveStaticContactEquilibrium');
const unit=a=>a.map(x=>x/Math.hypot(...a));
function fixture(grade=.1,crossfall=.05,mu=.8){
 const normal=unit([-crossfall,1,-grade]),mass=100,g=9.81,load=mass*g*normal[1];
 const contacts=[{id:'W',normal,heading:[0,0,1],pointColumns:[[1,0,0],[0,1,0],[0,0,1],[0,0,0]],spinIndex:3,radiusM:.3,compressionM:load/10000,stiffnessNpm:10000,dampingNspm:0,maxCompressionM:.2,maxNormalN:2000,friction:mu}];
 return {system:{massDiagonal:[mass,mass,mass,2],velocity:[0,0,0,0],externalForce:[0,-mass*g,0,0],contacts},brakeTorqueNm:[100]};
}
test('static equilibrium on slope and crossfall balances all coordinates and spin, zero work',()=>{
 for(const a of [-.15,0,.15])for(const b of [-.1,0,.1]){
  const f=fixture(a,b),before=JSON.stringify(f),r=solve(f);assert.ok(r.accepted,r.reason);assert.ok(r.stationary);assert.equal(r.workJ,0);assert.deepEqual(r.displacement,[0,0,0,0]);assert.ok(r.maxForceResidual<1e-8);const c=r.contacts[0];assert.ok(Math.hypot(c.longitudinalN,c.lateralN)<=c.limitN);assert.ok(Math.abs(c.brakeNm-c.longitudinalN*.3)<1e-8);assert.equal(JSON.stringify(f),before);
 }
});
test('insufficient friction, insufficient brake, moving state and open contact refuse',()=>{
 const f=fixture();assert.equal(solve({...f,brakeTorqueNm:[0]}).reason,'static-capacity');assert.equal(solve(fixture(.15,.1,.01)).reason,'static-capacity');f.system.velocity[0]=1e-15;assert.equal(solve(f).reason,'static-moving');f.system.velocity[0]=0;f.system.contacts[0].compressionM=0;assert.equal(solve(f).reason,'static-contact-envelope');
});
test('affine relaxation is a candidate, not an accepted stationary checkpoint',()=>{
 const f=fixture();f.system.contacts[0].compressionM*=.9;assert.equal(solve(f).accepted,false);const r=solve({...f,relaxCoordinates:[1]});assert.ok(r.accepted,r.reason);assert.equal(r.stationary,false);assert.ok(r.displacement[1]<0);const restored={...f,system:{...f.system,contacts:[{...f.system.contacts[0],compressionM:r.contacts[0].compressionM}]}};const c=solve(restored);assert.ok(c.accepted,c.reason);assert.equal(c.stationary,true);assert.ok(c.maxForceResidual<1e-8);
});
test('malformed bounds, duplicate coordinates and spin relaxation rejected',()=>{const f=fixture();assert.throws(()=>solve({...f,relaxCoordinates:[3]}),RangeError);assert.throws(()=>solve({...f,relaxCoordinates:[1,1]}),RangeError);assert.throws(()=>solve({...f,brakeTorqueNm:[NaN]}),RangeError);});
const step=await loadCapability('contact.stepModeratedVehicleContactInterval');
test('explicit static hold is zero-work, uses actual observation and refuses movement or changed support',()=>{
 const f=fixture(),c=f.system.contacts[0],transmission={wheels:[{id:'W',driven:true,braked:true,radiusM:.3,inertiaKgM2:2,normalN:981,friction:.8,slipStiffnessNsPerM:100}],groups:[{wheels:['W'],primary:true,weight:1,kind:'open',biasRatio:1}],mode:'primary',state:{mode:'primary',speedMps:0,angularRadS:[0]},driveTorqueNm:0,brakeTorqueNm:[100],durationS:.004,massKg:100};
 const input={system:{...f.system,durationS:.004},transmission,source:{budget:{initialWorkUJ:1000,workUJ:1000,spentUJ:0},maxMotorPowerW:100},staticHold:true,observeContacts:()=>[c]},before=JSON.stringify(input);
 const r=step(input);assert.ok(r.accepted,r.reason);assert.ok(r.staticHold);assert.equal(r.sourceWorkUJ,0);assert.equal(r.residualJ,0);assert.equal(r.matrixEliminations,0);assert.deepEqual(r.velocity,[0,0,0,0]);assert.deepEqual(r.budget,input.source.budget);assert.equal(JSON.stringify(input),before);
 assert.equal(step({...input,observeContacts:()=>[{...c,compressionM:c.compressionM+.001}]}).reason,'static-support-changed');assert.equal(step({...input,observeContacts:()=>[{...c,normal:[0,1,0]}]}).reason,'static-support-changed');assert.equal(step({...input,system:{...input.system,velocity:[.01,0,0,0]}}).reason,'static-moving');assert.equal(step({...input,transmission:{...transmission,driveTorqueNm:1}}).reason,'static-command');assert.equal(step({...input,transmission:{...transmission,brakeTorqueNm:[0]}}).reason,'static-command');
});
