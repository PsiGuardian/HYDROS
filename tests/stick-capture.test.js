import test from 'node:test';
import assert from 'node:assert/strict';
import {loadCapability} from '../plugin.js';
import {buildContactJacobian} from '../contact.js';
const step=await loadCapability('contact.stepModeratedVehicleContactInterval');
const unit=a=>a.map(x=>x/Math.hypot(...a));
function fixture(grade=.1,crossfall=.05,speed=-.005,mu=.8){
 const normal=unit([-crossfall,1,-grade]),mass=100,g=9.81,load=mass*g*normal[1];
 const c={id:'W',normal,heading:[0,0,1],pointColumns:[[1,0,0],[0,1,0],[0,0,1],[0,0,0]],spinIndex:3,radiusM:.3,compressionM:load/10000,stiffnessNpm:10000,dampingNspm:0,maxCompressionM:.2,maxNormalN:2000,friction:mu,slipStiffnessNsPerM:100,lateralStiffnessNsPerM:100};
 const j=buildContactJacobian(c),velocity=[...j.frame.forward.map(x=>x*speed),0];
 const system={durationS:.004,massDiagonal:[mass,mass,mass,2],velocity,externalForce:[0,-mass*g,0,0],contacts:[c],springs:[]};
 const transmission={wheels:[{id:'W',driven:true,braked:true,radiusM:.3,inertiaKgM2:2,normalN:load,friction:mu,slipStiffnessNsPerM:100}],groups:[{wheels:['W'],primary:true,weight:1,kind:'open',biasRatio:1}],mode:'primary',state:{mode:'primary',speedMps:velocity[2],angularRadS:[0]},driveTorqueNm:0,brakeTorqueNm:[100],durationS:.004,massKg:mass};
 const source={budget:{initialWorkUJ:1e6,workUJ:1e6,spentUJ:0},maxMotorPowerW:1000};
 const observeContacts=d=>[{...c,compressionM:c.compressionM-j.rows[0].reduce((s,x,i)=>s+x*d[i],0)}];
 return {system,transmission,source,observeContacts,stickCapture:true};
}
test('finite interval captures downhill slip, then certified static hold; release wakes without debit',()=>{
 for(const grade of [-.1,0,.1]){
  const f=fixture(grade,.05,grade<0?.005:-.005),before=JSON.stringify(f),r=step(f);assert.ok(r.accepted,r.reason);assert.equal(JSON.stringify(f),before);assert.ok(r.stickCapture);assert.ok(r.velocity.every(x=>x===0));assert.ok(r.displacement.some(x=>x!==0));assert.ok(r.slipLossJ>0);assert.ok(Math.abs(r.residualJ)<1e-8);assert.equal(r.sourceWorkUJ,0);
  const obs=d=>f.observeContacts(r.displacement.map((x,i)=>x+d[i]));const input={...f,stickCapture:false,staticHold:true,system:{...f.system,velocity:r.velocity,contacts:obs([0,0,0,0])},transmission:{...f.transmission,state:{...f.transmission.state,speedMps:0,angularRadS:[0]}},observeContacts:obs};
  const hold=step(input);assert.ok(hold.accepted,hold.reason);assert.ok(hold.staticHold);assert.equal(hold.sourceWorkUJ,0);
  const released=step({...input,staticHold:false,transmission:{...input.transmission,brakeTorqueNm:[0]}});assert.ok(released.accepted,released.reason);assert.ok(released.velocity.some(x=>Math.abs(x)>1e-6));assert.equal(released.sourceWorkUJ,0);
 }
});
test('inadmissible capture refuses atomically, no implicit fallback or motor work',()=>{
 for(const f of [fixture(.1,.05,-2),fixture(.1,.05,-.005,.001)]){const before=JSON.stringify(f),r=step(f);assert.equal(r.accepted,false);assert.equal(JSON.stringify(f),before);}
 const f=fixture();assert.equal(step({...f,transmission:{...f.transmission,brakeTorqueNm:[0]}}).reason,'stick-command');assert.equal(step({...f,transmission:{...f.transmission,driveTorqueNm:1}}).reason,'stick-command');
});
test('uphill candidate which would require injecting tangential work is refused',()=>{
 const f=fixture(.1,0,.0001),r=step(f);assert.equal(r.accepted,false);assert.equal(r.reason,'stick-capacity-or-work');
});
test('mixed candidate sticks only selected contact; remaining contact obeys sliding law',async()=>{
 const solve=await loadCapability('contact.solveEvolvingContactInterval'),a=fixture(.1,0,-.005),b=fixture(.1,0,-1),left=a.system.contacts[0],right=b.system.contacts[0],zeros=()=>[0,0,0];
 const c1={...left,id:'A',pointColumns:[...left.pointColumns,...Array.from({length:4},zeros)]},c2={...right,id:'B',spinIndex:7,pointColumns:[...Array.from({length:4},zeros),...right.pointColumns]};
 const system={durationS:.004,massDiagonal:[...a.system.massDiagonal,...b.system.massDiagonal],velocity:[...a.system.velocity,...b.system.velocity],externalForce:[...a.system.externalForce,...b.system.externalForce],contacts:[c1,c2],springs:[]};
 const input={system,observeContacts:d=>[c1,c2].map((c,i)=>({...c,compressionM:(i?b:a).observeContacts(d.slice(i*4,i*4+4))[0].compressionM})),brakeTorqueNm:[100,100],stickCapture:true};
 const r=solve({...input,stickWheelIds:['A']});assert.ok(r.accepted,r.reason);assert.deepEqual(r.stickWheelIds,['A']);assert.ok(r.velocity.slice(0,4).every(x=>x===0));assert.ok(r.velocity[6]<-.1);assert.ok(r.maxEndpointSlipMps<=1e-8);assert.ok(r.slipLossJ>0&&Math.abs(r.residualJ)<1e-8);assert.equal(solve(input).accepted,false);assert.throws(()=>solve({...input,stickWheelIds:['X']}),RangeError);assert.throws(()=>solve({...input,stickWheelIds:['A','A']}),RangeError);
});
