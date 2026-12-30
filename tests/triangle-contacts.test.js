import {test} from 'node:test';
import assert from 'node:assert/strict';
import {createTriangleContacts as contacts} from '../triangle-contacts.js';
import {createTextileDynamics} from '../textile-dynamics.js';

const face=[0,0,0,.2,0,0,0,.2,0],tri=[0,1,2],point=[.04,.04,.05];
const config={rest:point,bodyRest:face,bodyTriangles:tri};
const sheet={rest:[...face,...point],triangles:tri};
const near=(x,y)=>assert.ok(Math.abs(x-y)<1e-8,x+' ≠ '+y);

test('swept point separates progressively even when outside next frame’s query slab',()=>{
  const c=contacts(config),positions=[.04,.04,-.05];
  for(let i=0;i<5;i++){
    const r=c.surface({positions,previous:i?positions:point,mass:[1]});
    assert.equal(r,c.report);
    assert.equal(r.crossings,i===0?1:0);
    assert.equal(r.body,1);
    near(positions[2],Math.min(.004,-.05+.012*(i+1)));
    near(c.penetration[0],.004-positions[2]);
    near(r.maxResidual,c.penetration[0]);
  }
});

test('outward orientation repairs the interior only inside a finite facet',()=>{
  for(const [bodySide,bodyTriangles] of [[1,tri],[-1,[0,2,1]]]){
    const c=contacts({...config,bodySide,bodyTriangles,bodyPairs:[0,0]});
    const inside=[.04,.04,-.001],outside=[.17,.17,-.001];
    c.surface({positions:inside,mass:[1]});
    near(inside[2],.004);
    assert.equal(c.surface({positions:outside,mass:[1]}).body,0);
    near(outside[2],-.001);
    const previous=[.17,.17,.1];
    assert.equal(c.surface({positions:outside,previous,mass:[1]}).crossings,0);
  }
});

test('moving triangle crosses a stationary vertex and limited friction follows the support',()=>{
  const c=contacts({...config,bodySide:1,maxCorrection:.02,friction:.25});
  const positions=[.04,.04,.01];
  c.updateBody(face.map((v,i)=>v+[.01,0,.02][i%3]),face);
  const r=c.surface({positions,mass:[1]});
  assert.equal(r.crossings,1);
  near(positions[2],.024);
  near(positions[0],.04+.014*.25);
  near(r.maxResidual,0);
});

test('self contacts share corrections, preserve equal-mass centroid and exclude neighbors or seams',()=>{
  const positions=[...face,.04,.04,.001],mass=[1,1,1,1];
  const r=contacts(sheet).surface({positions,mass});
  assert.equal(r.self,1);
  assert.ok(positions[11]>.001&&positions[2]<0&&positions[5]<0&&positions[8]<0);
  near(positions[2]+positions[5]+positions[8]+positions[11],.001);
  for(const options of [{self:false},{seams:[3,0]},{triangles:[...tri,3,0,1]}]){
    const q=contacts({...sheet,...options}).surface({positions:[...face,.04,.04,.001],mass});
    assert.equal(q.self,0);
  }
});

test('distinct layers, rotating stride, pins, reset and diagnostics',()=>{
  const opts={...sheet,layers:[0,0,0,1],self:false,stride:2};
  const c=contacts(opts),positions=[...face,.04,.04,.001],mass=[0,0,0,0];
  assert.equal(c.surface({positions,mass}).interLayer,0);
  assert.equal(c.surface({positions,mass}).interLayer,1);
  near(c.report.penetration[3],.003);
  near(positions[11],.001);
  c.reset();near(c.penetration[3],0);
  mass[3]=1;
  assert.equal(c.surface({positions,mass}).interLayer,0);
  assert.equal(c.surface({positions,mass}).interLayer,1);
  near(positions[11],.004);
  assert.deepEqual(positions.slice(0,9),face);
  positions[11]=.001;
  assert.equal(contacts({...opts,stride:1,interLayer:false}).surface({positions,mass}).interLayer,0);
});

test('explicit pair filter, capped candidates and degeneracy are observable',()=>{
  const state={positions:[.04,.04,.001],mass:[1]};
  assert.equal(contacts({...config,bodyPairs:[]}).surface(state).tested,0);
  const c=contacts({...config,bodyTriangles:[0,0,1,...tri],bodyPairs:[0,0,0,1],maxCandidates:1});
  const r=c.surface(state);
  assert.equal(r.degenerate,1);assert.equal(r.tested,1);
  assert.equal(r.truncated,true);assert.equal(r.body,0);
});

test('large relative displacement, rigid translation, zero slide and teleports',()=>{
  const c=contacts(config),mass=[1];
  const positions=[.04,.04,-999999];
  assert.equal(c.surface({positions,previous:[.04,.04,999999],mass}).crossings,1);
  near(positions[2],-999999+.012);
  c.reset();
  assert.equal(c.surface({positions,mass}).body,0);
  const translated=face.map((v,k)=>k%3===0?v+900000:v);
  c.updateBody(translated,face);
  const transported=[900000.04,.04,.001];
  c.surface({positions:transported,previous:[.04,.04,.001],mass});
  near(transported[0],900000.04);near(transported[2],.004);
});

test('rejects invalid topology, budgets, non-finite/out-of-domain data and changed support',()=>{
  for(const opts of [{bodyPairs:[0,1]},{triangles:[0,1,2]},{seams:[0]},{layers:[]},
    {rest:[0,0,1000001]},{stride:0},{maxCandidates:257},{maxCorrection:-1},{friction:NaN}]){
    assert.throws(()=>contacts({...config,...opts}),RangeError);
  }
  const c=contacts(config),positions=[.04,.04,.001],mass=[1],bad=face.slice();
  assert.throws(()=>c.surface({positions,mass:[-1]}),RangeError);
  assert.throws(()=>c.surface({positions,mass,previous:[2e6,0,0]}),RangeError);
  assert.throws(()=>c.surface({positions:new Int32Array(3),mass}),RangeError);
  c.updateBody(bad);bad[0]=NaN;
  assert.throws(()=>c.surface({positions,mass}),RangeError);
  near(positions[2],.001);
});

test('textile dynamics delegates once per step and exposes residuals even with pinned vertices',()=>{
  const positions=[.04,.04,.001],c=contacts(config);
  const textile=createTextileDynamics({positions,triangles:[],gravity:[0,0,0],pins:[0],selfCollision:false});
  const r=textile.step({surface:c.surface});
  assert.equal(r.surface,c.report);
  near(r.penetration[0],.003);
  near(r.maxPenetration,.003);
});

test('deforming support uses current surface normal and contact-time barycentrics',()=>{
  const moving=[0,0,0,.2,0,0,.01,.2,.04];
  const c=contacts({...config,friction:0});
  c.updateBody(moving,face);
  const positions=[.04,.04,.004];
  const r=c.surface({positions,mass:[1]});
  assert.equal(r.crossings,1);
  near((positions[2]-.2*positions[1])/Math.sqrt(1.04),.004);
  near(r.maxResidual,0);
  near(positions[0],.04);
});

test('high-speed oblique crossing is sampled on the moving segment, not the unbounded plane',()=>{
  const c=contacts({...config,friction:0});
  const previous=[-999999,.04,999999],positions=[999999.08,.04,-999999];
  assert.equal(c.surface({positions,previous,mass:[1]}).crossings,1);
  near(positions[2],-999999+.012);
  c.reset();
  previous[1]=.19;positions[1]=.19;
  assert.equal(c.surface({positions,previous,mass:[1]}).crossings,0);
});

test('out-of-domain corrections are reported without invalidating the next input',()=>{
  const bodyRest=face.map((x,k)=>k%3===2?1e6:x);
  const c=contacts({...config,bodyRest,bodySide:1});
  const positions=[.04,.04,1e6];
  const r=c.surface({positions,mass:[1]});
  assert.equal(positions[2],1e6);
  assert.equal(r.outOfBounds,1);
  near(r.maxResidual,.004);
});
