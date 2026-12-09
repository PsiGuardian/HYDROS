import test from 'node:test';
import assert from 'node:assert/strict';
import {buildCompositeContactResponse as build,projectCompositeActuation as project,
 solveCompositeNormalImpact as impact} from '../composite-response.js';
import {loadCapability} from '../plugin.js';
const near=(x,y,t=1e-8)=>assert.ok(Math.abs(x-y)<=t,`${x} != ${y}`);
const c={id:'a',normal:[1,0,0],heading:[0,1,0],pointColumns:[[1,0,0],[0,1,0]]};
const d={...c,id:'b',normal:[0,1,0],heading:[1,0,0]};
const handle=build({massMatrix:[[2,1],[1,2]],contacts:[c,d]});
const base={generalizedVelocity:[0,0],generalizedForceColumns:[[1,0],[0,1]],biasGeneralizedForce:[0,0],
 actionLower:[-10,-10],actionUpper:[10,10],targetVelocity:[1,1],velocityWeights:[1,1],commandWeights:[1/9,1/9],
 horizonS:1,minNormalVelocityMps:[0,0]};
test('frozen response off-diagonal inertia; analytic regularized optimum and energy',()=>{
 const r=project(handle,base);assert.equal(r.accepted,true);
 r.actions.forEach(x=>near(x,1.5));r.generalizedVelocityAfter.forEach(x=>near(x,.5));
 near(r.kineticAfterJ,.75);near(r.actuatorWorkJ,.75);near(r.positiveActuatorWorkJ,.75);near(r.energyResidualJ,0);
 assert.equal(r.normalFloorThroughoutFrozenModel,true);
});
test('caps and redundant equality constraints, and no false reachable direction',()=>{
 const q={...base,actionUpper:[1,1],velocityConstraints:[{row:[1,-1],min:0,max:0},{row:[2,-2],min:0,max:0}]};
 const r=project(handle,q);assert.equal(r.accepted,true);r.actions.forEach(x=>near(x,1));r.generalizedVelocityAfter.forEach(x=>near(x,1/3));
 const u=project(handle,{...base,generalizedForceColumns:[[1,1]],actionLower:[-10],actionUpper:[10],commandWeights:[1],
 targetVelocity:[1,-1],velocityConstraints:[{row:[1,-1],min:1,max:1}]});
 assert.equal(u.accepted,false);
});
test('bias force, equilibrium candidate and signed positive work without cancellation',()=>{
 const h=build({massMatrix:[[1,0],[0,1]],contacts:[c]});
 const q={...base,minNormalVelocityMps:[0],actionLower:[-10,-10],actionUpper:[10,10],generalizedVelocity:[-1,0],biasGeneralizedForce:[0,0],
 targetVelocity:[1,0],velocityConstraints:[{row:[1,0],min:1,max:1}]};
 const r=project(h,q);assert.equal(r.accepted,true);near(r.actions[0],2);near(r.actuatorWorkJ,0);near(r.positiveActuatorWorkJ,.5);
 assert.equal(r.normalFloorThroughoutFrozenModel,false);
 assert.equal(project(h,{...q,maxPositiveActuatorWorkJ:.49}).accepted,false);
 const rest=project(h,{...base,minNormalVelocityMps:[0],biasGeneralizedForce:[-2,0],targetVelocity:[0,0],velocityConstraints:[{row:[1,0],min:0,max:0},{row:[0,1],min:0,max:0}]});
 assert.equal(rest.accepted,true);near(rest.actions[0],2);rest.acceleration.forEach(x=>near(x,0));
});
test('search exhaustion distinct from impossibility, cap remains enforced',()=>{
 const r=project(handle,{...base,actionUpper:[0,0],maxActiveSets:1});assert.equal(r.accepted,false);assert.equal(r.reason,'search-budget-exhausted');
 assert.throws(()=>project(handle,{...base,commandWeights:[0,1]}),/policy/);
});
test('redundant contact distributed capped impulses; existing public query extended',()=>{
 const h=build({massMatrix:[[1,0],[0,1]],contacts:[c,{...c,id:'repeat'}]});
 const q={generalizedVelocity:[-1,0],maxNormalImpulseNs:[.5,.5]};
 const r=impact(h,q);assert.equal(r.accepted,true);near(r.impulsesNs[0],.5);near(r.impulsesNs[3],.5);near(r.lossJ,.5);near(r.energyResidualJ,0);
 assert.equal(impact(h,{...q,maxNormalImpulseNs:[.49,.49]}).accepted,false);
});
test('bounded impact with unequal caps, zero cap, coupled inertia and separating contact',()=>{
 const h=build({massMatrix:[[1,0],[0,1]],contacts:[c,{...c,id:'repeat'}]});
 for(const caps of [[.25,.75],[0,1],[.75,.75],[1,1]]){
  const r=impact(h,{generalizedVelocity:[-1,0],maxNormalImpulseNs:caps});assert.equal(r.accepted,true);
  near(r.impulsesNs[0]+r.impulsesNs[3],1);assert.ok(r.impulsesNs[0]<=caps[0]&&r.impulsesNs[3]<=caps[1]);
 }
 const q=impact(handle,{generalizedVelocity:[-1,-1],maxNormalImpulseNs:[3,3]});assert.equal(q.accepted,true);near(q.impulsesNs[0],3);near(q.impulsesNs[3],3);
 assert.equal(impact(handle,{generalizedVelocity:[1,1],maxNormalImpulseNs:[0,0]}).accepted,true);
});
test('differential scalar actuator: analytic clamped optimum over 256 cases',()=>{
 let seed=8123;const rnd=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
 const h=build({massMatrix:[[2]],contacts:[{id:'one',normal:[1,0,0],heading:[0,1,0],pointColumns:[[1,0,0]]}]});
 for(let i=0;i<256;i++){
  const v=rnd()*2-1,b=rnd()*4-2,a=rnd()*3+.1,t=.05+rnd(),target=rnd()*4-2,w=.1+rnd()*3,r=.1+rnd(),lo=-3,hi=3;
  const B=a*t/2,baseline=v+t*b/2,raw=w*B*(target-baseline)/(w*B*B+r),lower=Math.max(lo,(-.2-baseline)/B);
  const x=project(h,{generalizedVelocity:[v],generalizedForceColumns:[[a]],biasGeneralizedForce:[b],actionLower:[lo],actionUpper:[hi],targetVelocity:[target],velocityWeights:[w],commandWeights:[r],horizonS:t,minNormalVelocityMps:[-.2]});
  if(lower>hi){assert.equal(x.accepted,false);continue;}
  assert.equal(x.accepted,true,JSON.stringify(x));near(x.actions[0],Math.max(lower,Math.min(hi,raw)),1e-7);near(x.energyResidualJ,0);
 }
});
test('new selective queries load',async()=>{
 for(const id of ['contact.projectCompositeActuation','contact.solveCompositeNormalImpact'])assert.equal(typeof await loadCapability(id),'function');
});

test('two-dimensional constrained projection agrees with independent polygon-edge minimization',()=>{
 let seed=9421;const rnd=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
 const h=build({massMatrix:[[1,0],[0,1]],contacts:[c]});
 const score=(u,target,w)=>u.reduce((v,x,i)=>v+(x-target[i])**2+w[i]*x*x,0);
 let count=0;
 for(let i=0;i<128;i++){
  const target=[rnd()*8-4,rnd()*8-4],w=[.1+rnd(),.1+rnd()],normal=[rnd()*2-1,rnd()*2-1],bound=rnd()*3-1.5;
  let poly=[[0,-2],[2,-2],[2,2],[0,2]];
  const signed=x=>x[0]*normal[0]+x[1]*normal[1]-bound;
  const clipped=[];
  for(let j=0;j<poly.length;j++){
   const a=poly[j],b=poly[(j+1)%poly.length],sa=signed(a),sb=signed(b);
   if(sa<=0)clipped.push(a);
   if((sa<0&&sb>0)||(sa>0&&sb<0)){const t=sa/(sa-sb);clipped.push(a.map((x,k)=>x+t*(b[k]-x)));}
  }
  poly=clipped;
  const r=project(h,{...base,generalizedForceColumns:[[1,0],[0,1]],commandWeights:w,targetVelocity:target,
   actionLower:[0,-2],actionUpper:[2,2],minNormalVelocityMps:[0],velocityConstraints:[{row:normal,min:-10,max:bound}]});
  if(!poly.length){assert.equal(r.accepted,false);continue;}
  const free=target.map((x,k)=>x/(1+w[k])),options=[...poly];
  if(free[0]>=0&&free[0]<=2&&Math.abs(free[1])<=2&&signed(free)<=0)options.push(free);
  for(let j=0;j<poly.length;j++){
   const a=poly[j],b=poly[(j+1)%poly.length],d=b.map((x,k)=>x-a[k]);
   const denom=d.reduce((v,x,k)=>v+x*x*(1+w[k]),0);
   if(!denom)continue;
   const t=Math.max(0,Math.min(1,d.reduce((v,x,k)=>v+x*(target[k]-(1+w[k])*a[k]),0)/denom));
   options.push(a.map((x,k)=>x+t*d[k]));
  }
  const expected=Math.min(...options.map(u=>score(u,target,w)));
  assert.equal(r.accepted,true,JSON.stringify(r));near(2*r.objective,expected,1e-7);count++;
 }
 assert.ok(count>60);console.log({polygonOracleAccepted:count,polygonOracleTotal:128});
});
