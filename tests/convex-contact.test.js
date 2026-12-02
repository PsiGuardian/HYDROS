import test from 'node:test';
import assert from 'node:assert/strict';
import {convexContactPort as p} from '../index.js';
const vertices=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
const triangles=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[3,7,6],[3,6,2],[0,4,7],[0,7,3],[1,2,6],[1,6,5]];
const shape=p.createShape(vertices,triangles);
const b=(id,positionM,extra={})=>({id,positionM,orientation:[1,0,0,0],massKg:3,shape,...extra});
const near=(x,y,t=1e-7)=>assert.ok(Math.abs(x-y)<=t,x+' != '+y);
test('convex: exact cube mass properties and translation invariance',()=>{const m=p.massProperties(vertices,triangles,3);near(m.volumeM3,8);m.centreOfMassM.forEach(x=>near(x,0));m.inertiaKgM2.forEach((row,i)=>row.forEach((v,j)=>near(v,i===j?2:0)));const t=p.massProperties(vertices.map(v=>v.map((x,i)=>x+[10,20,30][i])),triangles,3);t.centreOfMassM.forEach((x,i)=>near(x,[10,20,30][i]));assert.deepEqual(m.inertiaKgM2,t.inertiaKgM2);});
test('convex: tetrahedron volume centroid and full tensor',()=>{const m=p.massProperties([[0,0,0],[1,0,0],[0,1,0],[0,0,1]],[[0,2,1],[0,1,3],[0,3,2],[1,2,3]],1);near(m.volumeM3,1/6);m.centreOfMassM.forEach(x=>near(x,.25));m.inertiaKgM2.forEach((row,i)=>row.forEach((v,j)=>near(v,i===j?.075:.0125)));});
test('convex: rotated non-isotropic tensor',()=>{const s=p.createShape(vertices.map(v=>v.map((x,i)=>x*[1,2,3][i])),triangles);const q=[Math.SQRT1_2,0,0,Math.SQRT1_2];const m=p.inertia(b('a',[0,0,0],{shape:s,orientation:q}));near(m.localKgM2[0][0],13);near(m.worldKgM2[0][0],10);near(m.worldKgM2[1][1],13);near(m.worldKgM2[0][1],0);});
test('GJK: separation and EPA penetration witnesses for cubes',()=>{const a=b('a',[0,0,0]),z=b('b',[3,0,0]);const s=p.collision(a,z);assert.equal(s.status,'separated');near(s.separationLowerM,1);const o=p.collision(a,b('b',[1.5,0,0]));assert.equal(o.status,'penetrating');near(o.depthLowerM,.5);near(o.depthUpperM,.5);near(o.normal[0],1);o.pointA.forEach((x,i)=>near(x-o.pointB[i],o.normal[i]*o.depthLowerM));});
test('GJK/EPA: sphere-convex and rotated convex overlap',()=>{const a=b('a',[0,0,0]),s=b('s',[1.25,0,0],{shape:{kind:'sphere',radiusM:.5}});const o=p.collision(a,s,{toleranceM:1e-6});assert.equal(o.status,'penetrating');near(o.depthLowerM,.25,1e-5);const q=[Math.cos(Math.PI/8),0,0,Math.sin(Math.PI/8)];const r=p.collision(a,b('r',[2,0,0],{orientation:q}));assert.equal(r.status,'penetrating');near(r.depthLowerM,Math.SQRT2-1,1e-6);});
test('convex: invalid mesh and ambiguous contact fail explicitly, pure replay',()=>{assert.throws(()=>p.createShape(vertices,triangles.slice(1)),/manifold/);assert.throws(()=>p.createShape(vertices,triangles.map(f=>f.slice().reverse())),/inward/);const a=b('a',[0,0,0]),z=b('b',[2,0,0]),snap=JSON.stringify([a,z]);assert.equal(p.collision(a,z).status,'indeterminate');assert.deepEqual(p.collision(a,z),p.collision(a,z));assert.equal(JSON.stringify([a,z]),snap);});

test('GJK/EPA: independent planar SAT reference across rotated cuboids',()=>{
 let confirmed=0;
 for(const angle of [.15,.3,Math.PI/4,.9,1.3])for(const x of [.5,1.5,2.1,3]){
  const y=.2,c=Math.cos(angle),s=Math.sin(angle),a=b('a',[0,0,0]),z=b('z',[x,y,0],{orientation:[Math.cos(angle/2),0,0,Math.sin(angle/2)]});
  const axes=[[1,0],[0,1],[c,s],[-s,c]];
  const depth=Math.min(2,...axes.map(([u,v])=>Math.abs(u)+Math.abs(v)+Math.abs(u*c+v*s)+Math.abs(-u*s+v*c)-Math.abs(u*x+v*y)));
  const o=p.collision(a,z);
  if(o.status==='indeterminate')continue;
  confirmed++;
  if(depth<0)assert.equal(o.status,'separated',JSON.stringify(o));
  else {assert.equal(o.status,'penetrating',JSON.stringify(o));assert.ok(o.depthLowerM<=depth+1e-6&&o.depthUpperM>=depth-1e-6,JSON.stringify({depth,o}));}
 }
 assert.ok(confirmed>=18,'insufficient determinate queries: '+confirmed);
});
