import test from 'node:test';
import assert from 'node:assert/strict';
import {createTextileDynamics as create} from '../textile-dynamics.js';
import {loadCapability} from '../plugin.js';
const eq=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<tol,a+' vs '+b);
const free={positions:[0,0,0],triangles:[],gravity:[0,0,0],damping:0,follow:0,maxOffset:10};

test('TD-01: prepared ABI, free fall and reset replay',async()=>{
  assert.equal(await loadCapability('textile.createTextileDynamics'),create);
  const c=create({...free,gravity:[0,-10,0]});
  const first=c.step({dt:.01});
  eq(first.positions[1],-.001);
  eq(first.velocities[1],-.1);
  assert.equal(first,c.step({dt:.01}));
  eq(first.positions[1],-.003);
  eq(first.velocities[1],-.2);
  c.reset();
  eq(c.positions[1],0);
  eq(c.step({dt:.01}).positions[1],-.001);
});

test('TD-02: animated anchors, inertia, finite follower envelope',()=>{
  const c=create({...free,positions:[0,0,0,0,1,0],pins:[1],maxOffset:.025});
  const targets=[.1,0,0,.1,1,0];
  const r=c.step({targets});
  eq(r.positions[0],.075);eq(r.positions[3],.1);
  eq(r.velocities[3],6);
  c.reset(targets);
  eq(c.positions[0],.1);eq(c.velocities[0],0);
});

test('TD-03: directional response uses UV and distinct draped rest',()=>{
  const base={...free,triangles:[0,1,2],positions:[0,0,0,1.1,0,0,0,1,0],
    rest:[0,0,0,1,0,0,0,1,0],pins:[0,2],iterations:1,weft:1,warp:0,shear:0};
  const u=create({...base,uv:[0,0,1,0,0,1]}).step();
  const v=create({...base,uv:[0,0,0,1,1,0]}).step();
  eq(u.maxStrain,0);
  assert.ok(v.maxStrain>.05);
  const bias=create({...base,uv:[0,0,0,1,1,0],shear:1}).step();
  assert.ok(bias.maxStrain<v.maxStrain);
});

test('TD-04: bending spans resist folding across a shared edge',()=>{
  const patch={...free,triangles:[0,1,2,1,3,2],pins:[0,1,2],
    rest:[0,0,0,1,0,0,0,1,0,1,1,0],positions:[0,0,0,1,0,0,0,1,0,.5,.5,.70710678],
    warp:0,weft:0,shear:0};
  const flat=create({...patch,bend:0}).step();
  const bent=create({...patch,bend:1}).step();
  eq(flat.positions[9],.5);
  assert.ok(bent.positions[9]>.5);
});

test('TD-05: plane contact friction and contradictory pins',()=>{
  const planes=[0,0,1,0,0],input={...free,gravity:[4,-10,0]};
  eq(create({...input,friction:1}).step({planes}).positions[0],0);
  assert.ok(create({...input,friction:0}).step({planes}).positions[0]>0);
  eq(create({...free,pins:[0]}).step({planes:[0,0,1,0,.03]}).maxPenetration,.03);
});

test('TD-06: moving capsule and coincident sphere',()=>{
  const c=create(free);
  const r=c.step({capsules:[0,-1,0,0,1,0,.1]});
  eq(r.maxPenetration,0);eq(Math.hypot(...r.positions),.1);
  c.reset();
  eq(c.step({capsules:[0,0,0,0,0,0,.2]}).positions[0],.2);
  c.reset();
  eq(c.step({capsules:[.015,-1,0,.015,1,0,.02]}).positions[0],-.005);
});

test('TD-07: intra and interlayer hash, seams and near-rest exclusions',()=>{
  const base={...free,positions:[-.001,0,0,.001,0,0],thickness:.01};
  eq(create(base).step().pairs,0);
  eq(create({...base,layers:[0,1],selfCollision:false}).step().pairs,1);
  const r=create({...base,rest:[-.5,0,0,.5,0,0]}).step();
  eq(r.pairs,1);eq(r.positions[3]-r.positions[0],.01);
  const seam=create({...base,seams:[0,1],layers:[0,1]}).step();
  eq(seam.maxGap,0);eq(seam.pairs,0);
});

test('TD-08: explicit pair truncation, duplicate hash keys, residuals',()=>{
  const c=create({...free,positions:new Float32Array(12),layers:[0,1,2,3],pins:[0,1,2,3],maxPairs:2});
  const r=c.step();
  assert.equal(r.truncated,true);eq(r.pairs,2);eq(r.maxPenetration,.004);
});

test('TD-09: malformed topology or step rejected before changing positions',()=>{
  for(const settings of [{uv:[0]},{triangles:[0,0,0]},{warp:NaN},{seams:[1,0]},
    {layers:[-1]},{iterations:20},{thickness:-1},{maxOffset:0},{pins:[1]}])
    assert.throws(()=>create({...free,...settings}),RangeError);
  const c=create(free);
  for(const input of [{dt:NaN},{dt:0},{targets:[0,Infinity,0]},{capsules:[1]},
    {planes:[0,0,0,0,0]},{capsules:[0,0,0,0,0,0,-1]}])
    assert.throws(()=>c.step(input),RangeError);
  assert.deepEqual([...c.positions],free.positions);
});

test('TD-11: bounded capsule motion, per-sweep shared budget and full residual',()=>{
  const shell=[0,-1,0,0,1,0,.1],capsules=[...shell,...shell,...shell];
  const options={...free,iterations:3,maxOffset:.036};
  const full=create(options).step({capsules});
  eq(full.positions[0],-.1);eq(full.maxPenetration,0);
  const c=create({...options,maxCapsulePush:.002});
  const soft=c.step({capsules});
  eq(soft.positions[0],-.006);eq(soft.maxPenetration,.094);
  c.reset();
  eq(c.step({capsules:shell}).positions[0],-.006);
  const observe=create({...options,maxCapsulePush:0}).step({capsules});
  eq(observe.positions[0],0);eq(observe.maxPenetration,.1);
  for(const maxCapsulePush of [-1,NaN,null,Infinity])
    assert.throws(()=>create({...options,maxCapsulePush}),RangeError);
});

test('TD-12: independent capsule budgets per vertex and pinned reports',()=>{
  const options={...free,iterations:1,positions:[.001,0,0,.001,.1,0,.001,.2,0],
    maxCapsulePush:.001,pins:[2]};
  const r=create(options).step({capsules:[0,-1,0,0,1,0,.1]});
  eq(r.positions[0],.002);eq(r.positions[3],.002);eq(r.positions[6],.001);
  eq(r.maxPenetration,.099);
});

const membrane={...free,positions:[0,0,0,1,0,0,0,1,0],triangles:[0,1,2],follow:1,warp:0,weft:0,shear:0};
test('TD-13: extension inequality overrides target tracking, infeasible pins still reported',()=>{
  const targets=[0,0,0,2,0,0,0,1,0];
  const base={...membrane,maxOffset:.01,pins:[0,2],maxStretch:.25};
  const solved=create(base).step({targets});
  eq(solved.maxStretch,.25);
  eq(solved.positions[3],1.25);
  eq(solved.strain[0],.25,1e-6);
  eq(solved.strain[1],.25,1e-6);
  const fixed=create({...base,pins:[0,1,2]}).step({targets});
  eq(fixed.maxStretch,1);
  eq(fixed.positions[3],2);
  eq(fixed.compression[1],0);
});

test('TD-14: welded transitive seam stays closed during extension correction',()=>{
  const base={...membrane,maxStretch:.1,positions:[...membrane.positions,2,0,0,3,0,0],
    seams:[1,3,3,4],pins:[0,2]};
  const r=create(base).step({targets:[0,0,0,2,0,0,0,1,0,2,0,0,2,0,0]});
  eq(r.maxGap,0);eq(r.maxStretch,.1);eq(r.positions[12],1.1);
});

test('TD-15: shortening drives normal folds, keeps anchors and rejects rigid motion',()=>{
  const settings={...membrane,folds:1,maxFold:.004,pins:[0,2],maxStretch:.25};
  const c=create(settings);
  const shifted=membrane.positions.map((x,i)=>x+[2,4,0][i%3]);
  const quiet=c.step({targets:shifted});
  eq(Math.max(...quiet.fold),0);
  const targets=[0,0,0,.8,0,0,0,1,0];
  const r=c.step({targets});
  eq(r.fold[1],.004,1e-7);
  eq(r.fold[0],0);
  eq(r.positions[5],.004);
  eq(r.compression[1],1-Math.hypot(.8,.004),1e-6);
  const rotated=create(settings).step({targets:[0,0,0,0,0,.8,0,1,0]});
  eq(rotated.positions[3],-.004);
  eq(r.maxStretch,0);eq(r.maxStrain,r.compression[1],1e-6);
});

test('TD-16: single surface pass, outward response and post-contact correction',()=>{
  let calls=0;
  const c=create({...membrane,maxStretch:.25,pins:[2]});
  const sample={penetration:new Float32Array([0,.01,0]),maxResidual:.01,maxPenetration:.2};
  const r=c.step({surface({positions,previous,targets,previousTargets,mass,dt}){
    calls++;
    assert.equal(previous,c.positions);
    assert.deepEqual([...previousTargets],membrane.positions);
    assert.equal(mass[2],0);eq(dt,1/60);
    positions[3]=targets[3]+.3;
    return sample;
  }});
  assert.equal(calls,1);assert.equal(r.surface,sample);
  eq(r.positions[3],1.3);eq(r.positions[0],.05);
  eq(r.maxStretch,.25);
  eq(r.penetration[1],.01,1e-6);eq(r.maxPenetration,.01,1e-6);
  const before=r.strain;
  const reset=c.reset();
  assert.equal(reset.strain,before);eq(Math.max(...reset.strain),0);
  assert.equal(reset.surface,null);
});

test('TD-17: capsule, plane and pair residuals retained at the correct vertices',()=>{
  const c=create({...free,positions:[0,0,0,.001,0,0,.4,0,0],layers:[0,1,1],
    pins:[0,1,2],thickness:.01});
  const r=c.step({capsules:[.4,0,0,.4,0,0,.03],planes:[0,0,1,0,.02]});
  eq(r.penetration[0],.02,1e-6);
  eq(r.penetration[1],.009,1e-6);
  eq(r.penetration[2],.03,1e-6);
  eq(r.maxPenetration,.03);
});

test('TD-18: malformed extensions and invalid surface proposals rejected',()=>{
  for(const opt of [{folds:2},{maxFold:-1},{maxStretch:-1},{stretchIterations:0}])
    assert.throws(()=>create({...free,...opt}),RangeError);
  const c=create(free);
  for(const surface of [1,()=>({penetration:[NaN]}),()=>({maxResidual:-1}),
    ({positions})=>{positions[0]=NaN;},async()=>({})])
    assert.throws(()=>c.step({surface}),RangeError);
  assert.deepEqual([...c.positions],free.positions);
});

test('TD-19: isolated triangle capability contributes its measured residual',async()=>{
  const makeContacts=await loadCapability('textile.createTriangleContacts');
  const positions=[0,0,.001],cloth=create({...free,positions,maxStretch:.25});
  const bodyRest=[-1,-1,0,1,-1,0,0,1,0],bodyTriangles=[0,1,2];
  const contacts=makeContacts({rest:positions,bodyRest,bodyTriangles,
    thickness:.004,maxCorrection:.001,bodySide:1});
  const r=cloth.step({surface:contacts.surface});
  assert.equal(r.surface.body,1);
  eq(r.positions[2],.002);
  eq(r.penetration[0],.002,1e-8);
  eq(r.maxPenetration,.002,1e-8);
});

test('TD-21: optional correction radius survives extension conflict and surface projection',()=>{
  const base={...membrane,correctionRadius:.026,maxStretch:.22,stretchIterations:5,pins:[0,2]};
  const targets=[0,0,0,2,0,0,0,1,0];
  const r=create(base).step({targets,surface({positions}){positions[3]+=1;}});
  eq(Math.hypot(r.positions[3]-2,r.positions[4],r.positions[5]),.026);
  assert.ok(r.maxStretch>=.974-1e-10&&r.maxStretch<1);
  eq(r.positions[0],0);
  assert.throws(()=>create({...base,correctionRadius:-1}),RangeError);
  const c=create({...free,correctionRadius:.01});
  const q=c.step({planes:[0,0,1,0,.1]});
  eq(q.positions[1],.01);
  eq(q.maxPenetration,.09);
});

test('TD-22: welded correction envelope accounts for the complete target group',()=>{
  const input={...free,positions:[.001,0,0, .002,0,0, .003,0,0],
    seams:[0,1,1,2],correctionRadius:.005};
  const r=create(input).step({surface({positions}){positions.fill(.1);}});
  eq(r.maxGap,0);
  for(let i=0;i<9;i+=3)assert.ok(Math.hypot(r.positions[i]-input.positions[i],
    r.positions[i+1],r.positions[i+2])<=.005+1e-10);
  const fixed=create({...input,pins:[2]}).step();
  eq(fixed.positions[0],.003);eq(fixed.positions[3],.003);
});
