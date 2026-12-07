import test from 'node:test';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {createMomentFluxPlan as plan} from '../fluids-fluxus.js';
const check=(x,msg='assertion')=>{if(!x)throw Error(msg);};
const near=(a,b)=>check(Math.abs(a-b)<=1e-10*Math.max(1,Math.abs(a),Math.abs(b)),a+' != '+b);
const throws=f=>{let ok=false;try{f();}catch(e){ok=e instanceof RangeError;}check(ok,'RangeError expected');};
const pairs=[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]];
const raw=m=>{if(m===null)return Array(10).fill(0);const r=m.report(),v=r.meanVelocityMps;return [r.massKg,...r.momentumKgMps,...pairs.map(([i,j],k)=>r.dispersionKgM2ps2[k]+r.massKg*v[i]*v[j])];};
const totals=states=>states.reduce((a,m)=>raw(m).map((v,i)=>v+a[i]),Array(10).fill(0));
const compare=(a,b)=>a.forEach((v,i)=>near(v,b[i]));
test('FLUXUS: proportional portion preserves mean and covariance',()=>{
 const a=M.fromSamples([2,4,0,-2,-4,0],3),b=a.massPortion(1.5);
 check(b.massKg===1.5);compare(b.report().covarianceM2ps2,a.report().covarianceM2ps2);near(b.report().unresolvedKineticJ,a.report().unresolvedKineticJ/4);
 throws(()=>a.massPortion(7));throws(()=>a.massPortion(0));check(a.massKg===6);
});
test('FLUXUS: coarse donor to four fine receivers conserves every quadratic moment',()=>{
 const a=[M.fromSamples([3,1,0,-1,2,2],4),...Array.from({length:4},()=>M.fromUniform(1,2,[0,-1,0]))];
 const p=plan(5,Array.from({length:4},(_,i)=>({from:0,to:i+1,rateKgPerS:1,multiplicity:2})));
 const b=p.step(a,.5);check(p.inspect().representedFaces===8);check(b.work.groupedTransfers===4);near(b.states[0].massKg,4);
 for(let i=1;i<5;i++)near(b.states[i].massKg,3);
 compare(totals(a),totals(b.states));check(a[0].massKg===8);
});
test('FLUXUS: repeated descriptors and compact multiplicity agree',()=>{
 const a=[M.fromSamples([1,2,3,-4,5,6],10),M.fromUniform(1,20,[2,-1,0])];
 const x=plan(2,Array.from({length:64},()=>({from:0,to:1,rateKgPerS:.125})));
 const y=plan(2,[{from:0,to:1,rateKgPerS:.125,multiplicity:64}]);
 check(x.inspect().groupedInterfaces===1);check(y.inspect().representedFaces===64);
 const b=x.step(a,1).states,c=y.step(a,1).states;
 b.forEach((m,i)=>compare(raw(m),raw(c[i])));
});
test('FLUXUS: simultaneous donors, no same-step forwarding, exact empty state',()=>{
 const a=[M.fromUniform(1,2,[4,0,0]),M.fromUniform(1,1,[-1,0,0]),null];
 const p=plan(3,[{from:0,to:1,rateKgPerS:2},{from:1,to:2,rateKgPerS:1}]);
 const b=p.step(a,1).states;check(b[0]===null);near(b[1].report().meanVelocityMps[0],4);near(b[2].report().meanVelocityMps[0],-1);compare(totals(a),totals(b));
 throws(()=>plan(3,[{from:0,to:1,rateKgPerS:2},{from:1,to:2,rateKgPerS:2}]).step(a,1));
});
test('FLUXUS: mixing transfers bulk motion into unresolved kinetic dispersion',()=>{
 const a=[M.fromUniform(1,1,[3,0,0]),M.fromUniform(1,1,[-3,0,0])];
 const b=plan(2,[{from:0,to:1,rateKgPerS:1}]).step(a,1).states[1].report();
 near(b.resolvedKineticJ,0);near(b.unresolvedKineticJ,9);near(b.totalKineticJ,9);
});
test('FLUXUS: independent raw-moment oracle over 100 cyclic steps',()=>{
 let a=[M.fromSamples([2,1,0,-1,0,2],5),M.fromSamples([0,-3,1,1,3,-1],5),M.fromUniform(1,10,[1,2,3])];
 let b=a.map(raw);const faces=[{from:0,to:1,rateKgPerS:.25,multiplicity:4},{from:1,to:2,rateKgPerS:.5,multiplicity:2},{from:2,to:0,rateKgPerS:1}];
 const p=plan(3,faces),initial=totals(a);
 for(let t=0;t<100;t++){
  const out=b.map(v=>v.slice());for(const f of faces)for(let k=0;k<10;k++){const delta=b[f.from][k]*(f.rateKgPerS*(f.multiplicity??1)*.1/b[f.from][0]);out[f.from][k]-=delta;out[f.to][k]+=delta;}
  b=out;a=p.step(a,.1).states;a.forEach((m,i)=>compare(raw(m),b[i]));compare(totals(a),initial);
 }
});
test('FLUXUS: reject invalid plans, overdraw and precision loss without modifying input',()=>{
 const a=[M.fromUniform(1,2,[1,0,0]),null],before=raw(a[0]);
 for(const f of [{from:0,to:0,rateKgPerS:1},{from:0,to:2,rateKgPerS:1},{from:0,to:1,rateKgPerS:NaN},{from:0,to:1,rateKgPerS:1,multiplicity:0}])throws(()=>plan(2,[f]));
 const p=plan(2,[{from:0,to:1,rateKgPerS:2},{from:0,to:1,rateKgPerS:1}]);throws(()=>p.step(a,1));throws(()=>p.step(a,0));throws(()=>p.step([null,a[0]],1));throws(()=>plan(2,[{from:0,to:1,rateKgPerS:1e-30}]).step(a,1));compare(raw(a[0]),before);check(a[1]===null);
});
