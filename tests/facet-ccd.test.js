import test from 'node:test';
import assert from 'node:assert/strict';
import {linearSphereTriangleTimeOfImpact as q} from '../facet-ccd.js';
import {createFacetSupport,sweepFacetSupportSphere as sweep} from '../facet-support.js';
import {loadCapability} from '../plugin.js';
const triangleM=[[0,0,0],[2,0,0],[0,2,0]],base={triangleM,originM:[.5,.5,1],velocityMps:[0,0,-10],radiusM:.1,durationS:.2};
const near=(x,y)=>assert.ok(Math.abs(x-y)<1e-10,`${x} != ${y}`);
test('continuous face crossing, endpoints are both clear',()=>{
 const r=q(base);assert.equal(r.feature,'face');near(r.timeS,.09);assert.equal(q({...base,velocityMps:[0,0,0]}).status,'clear');
 assert.equal(q({...base,originM:[.5,.5,-1],velocityMps:[0,0,0]}).status,'clear');
});
test('edge and vertex contacts, infinite extensions are not accepted',()=>{
 const edge=q({...base,originM:[1,-1,0],velocityMps:[0,10,0]});assert.equal(edge.feature,'edge');near(edge.timeS,.09);
 const vertex=q({...base,originM:[-1,-1,0],velocityMps:[10,10,0]});assert.equal(vertex.feature,'vertex');near(vertex.timeS,(1-.1/Math.sqrt(2))/10);
 const miss=q({...base,originM:[3,-1,0],velocityMps:[0,10,0]});assert.equal(miss.status,'clear');
});
test('initial contact, tangency, finite time horizon and reversal',()=>{
 assert.equal(q({...base,originM:[.5,.5,.05]}).status,'initial-contact');
 near(q({...base,originM:[-1,-.1,0],velocityMps:[10,0,0]}).timeS,.1);
 assert.equal(q({...base,durationS:.08}).status,'clear');
 near(q({...base,triangleM:triangleM.slice().reverse()}).timeS,.09);
});
test('translation invariance within numerical tolerance, no input mutation',()=>{
 const offset=[1000,-100,2000],move=p=>p.map((x,i)=>x+offset[i]),before=JSON.stringify(base);
 near(q({...base,originM:move(base.originM),triangleM:triangleM.map(move)}).timeS,.09);assert.equal(JSON.stringify(base),before);
});
test('two levels and two co-earliest facets; subset is explicitly scoped',()=>{
 const positions=[...triangleM.flat(),...triangleM.map(([x,y,z])=>[x,y,z-2]).flat()];
 const h=createFacetSupport({surfaceId:'levels',revision:7,positions,indices:[0,1,2,2,1,0,3,4,5],facetIds:['top','top-reverse','bottom']});
 const r=sweep(h,base);near(r.timeS,.09);assert.deepEqual(r.hits.map(x=>x.facetId),['top','top-reverse']);assert.equal(r.revision,7);
 const s=sweep(h,{...base,durationS:1,facetIds:['bottom']});near(s.timeS,.29);assert.equal(s.scope,'declared-subset');
 assert.throws(()=>sweep(h,{...base,maxTests:1}),/budget/);
});
test('no hit in a gap between triangles',()=>{
 const h=createFacetSupport({surfaceId:'gap',revision:0,positions:[0,0,0,1,0,0,0,1,0,3,0,0,4,0,0,4,1,0],indices:[0,1,2,3,4,5],facetIds:['left','right']});
 assert.equal(sweep(h,{...base,originM:[2,.5,1]}).status,'clear');
});
test('degenerate geometry and invalid policy refused; public capability',async()=>{
 assert.throws(()=>q({...base,triangleM:[[0,0,0],[1,0,0],[2,0,0]]}),/degenerate/);
 assert.throws(()=>q({...base,radiusM:0}),/bounds/);
 assert.equal(await loadCapability('contact.linearSphereTriangleTimeOfImpact'),q);
 assert.equal(await loadCapability('support.sweepFacetSupportSphere'),sweep);
});

test('512 deterministic trajectories vs independent distance minimization',()=>{
 let seed=903;const rnd=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
 const segment=(x,y,a,b)=>{const u=b[0]-a[0],v=b[1]-a[1],t=Math.max(0,Math.min(1,((x-a[0])*u+(y-a[1])*v)/(u*u+v*v)));return (x-a[0]-t*u)**2+(y-a[1]-t*v)**2;};
 let compared=0,hits=0;
 for(let i=0;i<512;i++){
  const originM=[rnd()*8-4,rnd()*8-4,rnd()*8-4],velocityMps=[rnd()*8-4,rnd()*8-4,rnd()*8-4],radiusM=.05+rnd()*.8,durationS=1,r2=radiusM**2;
  const distance=t=>{const [x,y,z]=originM.map((p,j)=>p+t*velocityMps[j]);return z*z+(x>=0&&y>=0&&x+y<=2?0:Math.min(segment(x,y,[0,0],[2,0]),segment(x,y,[2,0],[0,2]),segment(x,y,[0,2],[0,0])));};
  let l=0,r=1;for(let j=0;j<90;j++){const a=(2*l+r)/3,b=(l+2*r)/3;if(distance(a)<=distance(b))r=b;else l=a;}
  const minTime=(l+r)/2,min=distance(minTime);
  if(Math.abs(min-r2)<1e-8)continue; // numerical reference cannot certify near-tangency
  const actual=q({triangleM,originM,velocityMps,radiusM,durationS});compared++;
  if(min>r2){assert.equal(actual.status,'clear');continue;}
  hits++;let expected=0;
  if(distance(0)>r2){l=0;r=minTime;for(let j=0;j<90;j++){const t=(l+r)/2;if(distance(t)<=r2)r=t;else l=t;}expected=r;}
  assert.notEqual(actual.timeS,null);assert.ok(Math.abs(actual.timeS-expected)<1e-8,`${actual.timeS} != ${expected}`);
 }
 assert.ok(compared>=500&&hits>10);console.log({compared,hits});
});
