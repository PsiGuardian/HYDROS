import test from 'node:test';
import assert from 'node:assert/strict';
import {loadCapability} from '../plugin.js';
import {solveSmallLinear,solveSmallLinearMany} from '../numeric-kernel.js';
const solve=await loadCapability('contact.solveEvolvingContactInterval'),affine=await loadCapability('contact.solveCompliantContactInterval');
const near=(a,b,tol=1e-8)=>assert.ok(Math.abs(a-b)<=tol,`${a} != ${b}`);
const unit=a=>a.map(x=>x/Math.hypot(...a));
const base={id:'wheel',normal:[0,1,0],heading:[0,0,1],pointColumns:[[0,0,1],[0,1,0],[0,0,0]],spinIndex:2,radiusM:.3,compressionM:.02,stiffnessNpm:10000,dampingNspm:0,maxCompressionM:.2,maxNormalN:2000,friction:.2,slipStiffnessNsPerM:100,lateralStiffnessNsPerM:100};
function fixture(velocity=[0,0,0],compressionM=.02){return {durationS:.004,massDiagonal:[100,100,2],velocity,externalForce:[0,-200,0],contacts:[{...base,compressionM}],springs:[]};}
const flat=(input,d)=>[{...base,compressionM:input.contacts[0].compressionM-d[1]}];
test('multi-RHS elimination agrees bitwise, isolates inputs, refuses singular matrices',()=>{
 const A=[[2,1,-1],[4,2,3],[1,-2,1]],B=[[3,4,5],[1,0,0],[0,1,0],[0,0,1]],before=JSON.stringify([A,B]);
 assert.deepEqual(solveSmallLinearMany(A,B),B.map(b=>solveSmallLinear(A,b)));assert.equal(JSON.stringify([A,B]),before);
 const x=solveSmallLinearMany(A,B);for(let j=0;j<B.length;j++)A.forEach((row,i)=>near(row.reduce((s,v,k)=>s+v*x[j][k],0),B[j][i]));assert.equal(solveSmallLinearMany([[1,2],[2,4]],[[1,0],[0,1]]),null);
});
test('evolving flat closed contact preserves affine solution and one elimination per trial',()=>{
 const input=fixture([.4,.02,1]),a=affine(input),r=solve({system:input,observeContacts:d=>flat(input,d)});assert.ok(a.accepted&&r.accepted,r.reason);
 r.velocity.forEach((x,i)=>near(x,a.velocity[i],1e-11));near(r.contacts[0].normalN,a.contacts[0].normalN,1e-8);near(r.deltaElasticJ,a.deltaElasticJ);assert.equal(r.matrixEliminations,r.geometryIterations);assert.equal(r.linearSolves,3*r.geometryIterations);assert.equal(r.contacts[0].normalRow[2],0);
});
test('unilateral tire separates, free-flies and recontacts without tensile force or energy reset',()=>{
 let input=fixture([0,.6,0],.001),events=[],free=0,residual=0;
 for(let i=0;i<500;i++){
  const before=JSON.stringify(input),r=solve({system:input,observeContacts:d=>flat(input,d)});assert.ok(r.accepted,`${i} ${r.reason}`);assert.equal(JSON.stringify(input),before);const c=r.contacts[0];assert.ok(c.normalN>=0);assert.equal(c.normalRow[2],0);if(!c.contactBefore&&!c.contactAfter){assert.equal(c.normalN,0);near(c.longitudinalN,0,0);free++;}if(c.transition!=='none')events.push(c.transition);residual+=r.residualJ;input={...input,velocity:r.velocity,contacts:[{...input.contacts[0],compressionM:c.compressionM}]};
 }
 assert.ok(free>0);assert.deepEqual(events.slice(0,2),['separation','recontact']);assert.ok(Math.abs(residual)<1e-6,residual);
});
test('continuous piecewise height crosses crease; secant work and positive-part potential close',()=>{
 const h=z=>.08*Math.max(0,z),normal=z=>unit([0,1,z<0?0:-.08]);let z=-.01,y=-.02,input=fixture([2,0,6.6]),crossed=false,residual=0,maxCorrection=0;
 for(let i=0;i<40;i++){
  const c0=h(z)-y;input={...input,contacts:[{...base,normal:normal(z),compressionM:c0}]};const before=JSON.stringify(input);
  const r=solve({system:input,observeContacts:d=>[{...base,normal:normal(z+d[0]),compressionM:h(z+d[0])-y-d[1]}]});assert.ok(r.accepted,`${i} ${r.reason}`);assert.equal(JSON.stringify(input),before);assert.equal(r.contacts[0].normalRow[2],0);if(z<0&&z+r.displacement[0]>=0)crossed=true;z+=r.displacement[0];y+=r.displacement[1];near(r.contacts[0].compressionM,h(z)-y,1e-12);maxCorrection=Math.max(maxCorrection,r.contacts[0].normalRowCorrection);residual+=r.residualJ;input={...input,velocity:r.velocity};
 }
 assert.ok(crossed&&maxCorrection>0);assert.ok(Math.abs(residual)<1e-6,residual);
});
test('discontinuous observation, excessive domain and tire damping refuse without mutation',()=>{
 const input=fixture([1,0,0]),before=JSON.stringify(input);const jump=solve({system:input,observeContacts:d=>[{...base,compressionM:.02+(d[0]>0?.1:0)-d[1]}]});assert.equal(jump.reason,'geometry-gradient');assert.equal(JSON.stringify(input),before);
 assert.equal(solve({system:input,observeContacts:d=>d[0]===0?flat(input,d):null}).reason,'geometry-domain');assert.throws(()=>solve({system:{...input,contacts:[{...base,dampingNspm:1}]},observeContacts:d=>flat(input,d)}),RangeError);
});
test('funded evolving interval debits the same integer source contract exactly once, refuses unaffordable or excess power',()=>{
 const system={...fixture([.4,0,2]),externalForce:[0,-200,20]},budget={initialWorkUJ:1000000,workUJ:1000000,spentUJ:0},source={budget,maxMotorPowerW:1000},before=JSON.stringify([system,source]);
 const r=solve({system,source,observeContacts:d=>flat(system,d)});assert.ok(r.accepted,r.reason);assert.equal(r.motorWorkJ,r.externalWorkByCoordinateJ[2]);assert.equal(r.sourceWorkUJ,Math.ceil(r.motorWorkJ*1e6));assert.equal(r.budget.spentUJ,r.sourceWorkUJ);assert.equal(r.budget.workUJ+r.budget.spentUJ,budget.initialWorkUJ);assert.equal(JSON.stringify([system,source]),before);
 const empty={initialWorkUJ:0,workUJ:0,spentUJ:0};assert.equal(solve({system,source:{budget:empty,maxMotorPowerW:1000},observeContacts:d=>flat(system,d)}).reason,'insufficient-work');assert.equal(solve({system,source:{budget,maxMotorPowerW:0},observeContacts:d=>flat(system,d)}).reason,'motor-power');
 const negative={...system,externalForce:[0,-200,-20]};assert.equal(solve({system:negative,source,observeContacts:d=>flat(negative,d)}).reason,'reverse-source-work');assert.equal(JSON.stringify([system,source]),before);
});
