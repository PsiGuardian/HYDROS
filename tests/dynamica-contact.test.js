import test from 'node:test';
import assert from 'node:assert/strict';
import {linearCapsuleTriangleTimeOfImpact as capsule,linearSphereTriangleTimeOfImpact as sphere} from '../facet-ccd.js';
import {linearConvexTriangleTimeOfImpact as convex,boundRotatingConvexTriangleSweep as bound} from '../facet-convex-ccd.js';
import {createFacetSupport,sweepFacetSupportCapsule,sampleSphereFacetContacts} from '../facet-support.js';
import {buildCompositeContactResponse as build,observeCompositeContactResponse as observe,evaluateCompositeContactImpulse as evaluate,solveCompositeNormalImpact as solve} from '../composite-response.js';
import {binary64Ticks} from '../residuum.js';
import {loadCapability} from '../plugin.js';
const triangleM=[[0,0,0],[2,0,0],[0,2,0]],base={triangleM,startM:[-1,.5,1],endM:[3,.5,1],velocityMps:[0,0,-10],radiusM:.1,durationS:.2};
const near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}`);
test('capsule interior strikes even though both endpoints miss',()=>{
 const r=capsule(base);assert.equal(r.status,'impact');near(r.timeS,.09);assert.equal(r.capsuleFeature,'axis');
 for(const originM of [base.startM,base.endM])assert.equal(sphere({...base,originM}).status,'clear');
 assert.equal(capsule({...base,durationS:.08}).status,'clear');
});
test('capsule piercing at initial time, coplanar crossing, zero-length reduction',()=>{
 assert.equal(capsule({...base,startM:[.5,.5,-2],endM:[.5,.5,2]}).status,'initial-contact');
 assert.equal(capsule({...base,startM:[-1,.5,0],endM:[3,.5,0]}).status,'initial-contact');
 const originM=[.5,.5,1];near(capsule({...base,startM:originM,endM:originM}).timeS,sphere({...base,originM}).timeS);
});
test('capsule vertex against axis, reversed segment and triangle',()=>{
 const q={...base,startM:[-1,-1,-1],endM:[-1,-1,1],velocityMps:[10,10,0]};
 near(capsule(q).timeS,(1-.1/Math.sqrt(2))/10);
 near(capsule({...q,startM:q.endM,endM:q.startM,triangleM:triangleM.slice().reverse()}).timeS,capsule(q).timeS);
});
test('near-parallel interior is indeterminate rather than false clear',()=>{
 const q={...base,startM:[-1,4,1],endM:[3,4+1e-12,1],velocityMps:[0,0,0]};
 assert.equal(capsule(q).status,'indeterminate');
});
test('composite capsule co-earliest hits and scope, unresolved propagates',()=>{
 const handle=createFacetSupport({surfaceId:'s',revision:4,positions:triangleM.flat(),indices:[0,1,2,2,1,0],facetIds:['b','a']});
 const r=sweepFacetSupportCapsule(handle,base);near(r.timeS,.09);assert.deepEqual(r.hits.map(x=>x.facetId),['a','b']);
 assert.equal(sweepFacetSupportCapsule(handle,{...base,facetIds:['a']}).scope,'declared-subset');
 assert.equal(sweepFacetSupportCapsule(handle,{...base,startM:[-1,4,1],endM:[3,4+1e-12,1],velocityMps:[0,0,0]}).status,'indeterminate');
 assert.throws(()=>sweepFacetSupportCapsule(handle,{...base,maxTests:1}),/budget/);
});
test('capsule differential vs nested convex distance minimization',()=>{
 let seed=8123;const rnd=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
 const seg=(x,y,a,b)=>{const u=b[0]-a[0],v=b[1]-a[1],t=Math.max(0,Math.min(1,((x-a[0])*u+(y-a[1])*v)/(u*u+v*v)));return (x-a[0]-t*u)**2+(y-a[1]-t*v)**2;};
 const point=(x,y,z)=>z*z+(x>=0&&y>=0&&x+y<=2?0:Math.min(seg(x,y,[0,0],[2,0]),seg(x,y,[2,0],[0,2]),seg(x,y,[0,2],[0,0])));
 const minimize=f=>{let l=0,r=1;for(let j=0;j<75;j++){const a=(2*l+r)/3,b=(l+2*r)/3;if(f(a)<=f(b))r=b;else l=a;}const t=(l+r)/2;return [t,Math.min(f(t),f(0),f(1))];};
 let count=0,hits=0;
 for(let i=0;i<256;i++){
  const startM=Array.from({length:3},()=>rnd()*6-3),endM=Array.from({length:3},()=>rnd()*6-3),velocityMps=Array.from({length:3},()=>rnd()*6-3),radiusM=.05+rnd()*.6,r2=radiusM**2;
  const distance=t=>minimize(s=>point(...startM.map((x,j)=>x+s*(endM[j]-x)+t*velocityMps[j])))[1];
  const [t,min]=minimize(distance);if(Math.abs(min-r2)<1e-8)continue;
  const actual=capsule({triangleM,startM,endM,velocityMps,radiusM,durationS:1});count++;
  if(min>r2){assert.equal(actual.status,'clear');continue;}
  hits++;let expected=0;
  if(distance(0)>r2){let l=0,r=t;if(distance(r)>r2)r=1;for(let j=0;j<65;j++){const mid=(l+r)/2;if(distance(mid)<=r2)r=mid;else l=mid;}expected=r;}
  assert.notEqual(actual.timeS,null,JSON.stringify({startM,endM,velocityMps,radiusM,actual}));near(actual.timeS,expected,2e-8);
 }
 assert.ok(count>=250&&hits>20);console.log({capsuleCompared:count,capsuleHits:hits});
});
const verticesLocalM=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
const triangles=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[3,7,6],[3,6,2],[0,4,7],[0,7,3],[1,2,6],[1,6,5]];
const cube={verticesLocalM,triangles,originM:[.5,.5,2],velocityMps:[0,0,-3],durationS:2,triangleM};
test('exact convex SAT rational first and last times, Float64 enclosure',()=>{
 const r=convex(cube);assert.equal(r.status,'impact');assert.deepEqual(r.timeRationalS,['1','3']);assert.deepEqual(r.exitRationalS,['1','1']);
 const [l,h]=r.timeBracketS;assert.ok(3n*binary64Ticks(l)<=1n<<1074n&&3n*binary64Ticks(h)>=1n<<1074n);
 assert.equal(convex({...cube,durationS:l}).status,'clear');assert.equal(convex({...cube,durationS:h}).status,'impact');
});
test('exact convex initial closed-set contact and near miss',()=>{
 assert.equal(convex({...cube,originM:[.5,.5,1]}).status,'initial-contact');
 assert.equal(convex({...cube,originM:[3+Number.EPSILON*2,.5,2]}).status,'clear');
 const grazing=convex({...cube,originM:[3,0,2]});assert.equal(grazing.status,'impact');
 assert.equal(convex({...cube,triangleM:triangleM.slice().reverse()}).status,'impact');
 assert.throws(()=>convex({...cube,triangles:triangles.slice(1)}),/manifold/);
 assert.throws(()=>convex({...cube,maxAxes:1}),/budget/);
});
test('exact convex SAT agrees with analytic axis-aligned box and rectangular plane split',()=>{
 // Large triangle covers the box footprint, so z interval alone determines first contact.
 for(let i=1;i<=128;i++){
  const height=1+i/16,speed=(i%7)+1,durationS=2,tri=[[-20,-20,0],[20,-20,0],[0,20,0]];
  const r=convex({...cube,originM:[0,0,height],velocityMps:[0,0,-speed],durationS,triangleM:tri});
  const numerator=BigInt(i),denominator=16n*BigInt(speed);
  if(numerator>2n*denominator){assert.equal(r.status,'clear');continue;}
  const [a,b]=r.timeRationalS.map(BigInt);assert.equal(a*denominator,b*numerator);
 }
});
const contacts=[{id:'a',normal:[1,0,0],heading:[0,1,0],pointColumns:[[1,0,0],[0,1,0]]},{id:'b',normal:[0,1,0],heading:[1,0,0],pointColumns:[[1,0,0],[0,1,0]]}];
test('Delassus with coupled non-diagonal inertia; impulse-work identity',()=>{
 const handle=build({massMatrix:[[2,1],[1,2]],contacts}),q=observe(handle);
 near(q.delassus[0][0],2/3);near(q.delassus[0][3],-1/3);near(q.delassus[3][0],-1/3);
 const r=evaluate(handle,{generalizedVelocity:[-1,-1],impulsesNs:[3,0,0,3,0,0],friction:[0,0],maxNormalImpulseNs:[3,3]});
 assert.equal(r.accepted,true);r.generalizedVelocityAfter.forEach(x=>near(x,0));near(r.kineticChangeJ,-3);near(r.energyResidualJ,0);
});
test('coupled plastic impact requires simultaneous impulses; budget rejection',()=>{
 const handle=build({massMatrix:[[2,1],[1,2]],contacts});
 const r=solve(handle,{generalizedVelocity:[-1,-1],maxNormalImpulseNs:[4,4]});assert.equal(r.accepted,true);near(r.impulsesNs[0],3);near(r.impulsesNs[3],3);near(r.lossJ,3);
 assert.equal(solve(handle,{generalizedVelocity:[-1,-1],maxNormalImpulseNs:[2,4]}).accepted,false);
 const separating=solve(handle,{generalizedVelocity:[1,1],maxNormalImpulseNs:[0,0]});assert.equal(separating.accepted,true);
 assert.equal(evaluate(handle,{generalizedVelocity:[-1,-1],impulsesNs:[0,1,0,0,0,0],friction:[0,0],maxNormalImpulseNs:[4,4]}).accepted,false);
});
test('redundant normals, SPD refusal, immutable observation',()=>{
 const handle=build({massMatrix:[[1,0],[0,1]],contacts:[contacts[0],{...contacts[0],id:'repeat'}]});
 assert.equal(solve(handle,{generalizedVelocity:[-1,0],maxNormalImpulseNs:[2,2]}).accepted,true);
 // POTENTIA: distributed capped impulses now admitted; test the actual equilibrium.
 const shared=solve(handle,{generalizedVelocity:[-1,0],maxNormalImpulseNs:[.5,.5]});assert.equal(shared.accepted,true);near(shared.impulsesNs[0],.5);near(shared.impulsesNs[3],.5);
 assert.equal(solve(handle,{generalizedVelocity:[-1,0],maxNormalImpulseNs:[.49,.49]}).accepted,false);
 assert.throws(()=>build({massMatrix:[[1,2],[2,1]],contacts}),/positive definite/);
 const o=observe(handle);o.rows[0][0]=42;assert.equal(observe(handle).rows[0][0],1);
});
test('new selective capabilities load',async()=>{
 for(const id of ['contact.linearCapsuleTriangleTimeOfImpact','support.sweepFacetSupportCapsule','contact.linearConvexTriangleTimeOfImpact','contact.buildCompositeContactResponse','contact.observeCompositeContactResponse','contact.evaluateCompositeContactImpulse','contact.solveCompositeNormalImpact'])assert.equal(typeof await loadCapability(id),'function');
});

test('rotation envelope clear only under declared bound; possible contact never impact',()=>{
 const r=bound({...cube,maxAngularSpeedRadps:0});assert.equal(r.status,'possible-contact');assert.deepEqual(r.earliestPossibleRationalS,['1','3']);
 const far=bound({...cube,originM:[100,100,2],maxAngularSpeedRadps:5});assert.equal(far.status,'certified-clear-under-declared-bound');
 const q=bound({...cube,originM:[3.5,0,2],maxAngularSpeedRadps:1});assert.equal(q.status,'possible-contact');
 assert.equal(convex({...cube,originM:[3.5,0,2]}).status,'clear');
 assert.throws(()=>bound({...cube,maxAngularSpeedRadps:-1}),/bound/);
});
test('sampled sphere witnesses preserve facet identity and distinct corner normals',()=>{
 const handle=createFacetSupport({surfaceId:'corner',revision:2,positions:[0,0,0,2,0,0,0,2,0,0,0,2],indices:[0,1,2,0,2,3],facetIds:['floor','wall']});
 const r=sampleSphereFacetContacts(handle,{centreM:[.5,.5,.5],radiusM:.5});
 assert.equal(r.status,'candidate');assert.equal(r.contacts.length,2);
 assert.deepEqual(r.contacts.map(x=>x.normal),[[0,0,1],[1,0,0]]);
 for(const x of r.contacts)near(x.gapM,0);
 assert.equal(sampleSphereFacetContacts(handle,{centreM:[0,.5,0],radiusM:.5}).status,'indeterminate');
 assert.equal(sampleSphereFacetContacts(handle,{centreM:[3,3,3],radiusM:.5}).status,'clear');
});
