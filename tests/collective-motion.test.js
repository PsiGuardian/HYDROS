import test from 'node:test';
import assert from 'node:assert/strict';
import {observeCollectiveRigidMotion as observe,mixedRigidInertia} from '../rigid-contact.js';
const near=(x,y)=>assert.ok(Math.abs(x-y)<=1e-10*Math.max(1,Math.abs(y)),`${x} != ${y}`);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const b=(id,positionM,massKg=2,shape={kind:'box',halfM:[.05,.1,.15]})=>({id,fixed:false,massKg,positionM,shape,orientation:[1,0,0,0],velocityMps:[0,0,0],angularMomentum:[0,0,0]});
const spin=(b,v,w)=>({...b,velocityMps:v,angularMomentum:mixedRigidInertia(b).worldKgM2.map(row=>row.reduce((s,x,i)=>s+x*w[i],0))});
const audit=r=>{near(r.totalKineticJ,r.collectiveTranslationJ+r.collectiveRotationJ+r.relativeKineticJ);r.residualLinearMomentumNs.forEach(x=>near(x,0));r.residualAngularMomentumKgM2ps.forEach(x=>near(x,0));assert.ok(r.relativeKineticJ>=0);};
test('CONCORDANTIA: collective translation and rotation for unequal mixed bodies',()=>{
 const bodies=[b('a',[-.2,0,0],1),b('b',[.1,0,0],2,{kind:'sphere',radiusM:.07}),b('c',[0,0,0],3)];
 const V=[1,-2,.3],W=[.5,2,-1];const state=bodies.map(x=>spin(x,cross(W,x.positionM).map((v,i)=>v+V[i]),W)),before=JSON.stringify(state);
 const r=observe(state);audit(r);r.centreVelocityMps.forEach((v,i)=>near(v,V[i]));r.angularRadps.forEach((v,i)=>near(v,W[i]));near(r.relativeKineticJ,0);assert.equal(JSON.stringify(state),before);
});
test('CONCORDANTIA: opposing spin and separation are not collective energy',()=>{
 const a=spin(b('a',[-.2,0,0]),[-1,0,0],[0,0,3]),c=spin(b('b',[.2,0,0]),[1,0,0],[0,0,-3]);const r=observe([a,c]);audit(r);near(r.collectiveTranslationJ,0);near(r.collectiveRotationJ,0);near(r.relativeKineticJ,r.totalKineticJ);
});
test('CONCORDANTIA: Galilean invariance of residual and detached reports',()=>{
 const a=spin(b('a',[.2,-.3,0],3),[.1,2,-1],[.3,.4,.5]),c=spin({...b('b',[.7,.3,.2],7),orientation:[Math.SQRT1_2,0,0,Math.SQRT1_2]},[.5,-1,0],[2,-1,0]);const base=observe([a,c]),shifted=observe([a,c].map(x=>({...x,positionM:x.positionM.map((v,i)=>v+[3,-2,4][i]),velocityMps:x.velocityMps.map((v,i)=>v+[1,2,3][i])})));audit(base);audit(shifted);near(base.relativeKineticJ,shifted.relativeKineticJ);near(base.collectiveRotationJ,shifted.collectiveRotationJ);base.residuals[0].relativeVelocityMps[0]=100;assert.notEqual(observe([a,c]).residuals[0].relativeVelocityMps[0],100);
});
test('CONCORDANTIA: single body and invalid admissions',()=>{const a=spin(b('a',[1,2,3]),[1,2,3],[.2,1,3]);const r=observe([a]);audit(r);near(r.relativeKineticJ,0);assert.throws(()=>observe([]),/count/);assert.throws(()=>observe([a,a]),/duplicate/);assert.throws(()=>observe([{...a,fixed:true}]),/mobile/);assert.throws(()=>observe([null]),/mobile/);});
test('CONCORDANTIA: convex full tensor and spatial rotation covariance',()=>{
 const shape={kind:'convex',vertices:[[0,0,0],[.2,0,0],[0,.3,0],[0,0,.4]],triangles:[[0,2,1],[0,1,3],[0,3,2],[1,2,3]]};
 const a=spin({...b('a',[0,0,0],4,shape),friction:.5,restitution:0},[1,-2,3],[.4,.1,.3]),c=spin(b('c',[.5,.1,-.2],3),[-.2,1,.5],[.1,2,-1]);
 const r=observe([a,c]),rot=([x,y,z])=>[-y,x,z],q=[Math.SQRT1_2,0,0,Math.SQRT1_2];
 const rr=observe([a,c].map(x=>({...x,positionM:rot(x.positionM),velocityMps:rot(x.velocityMps),angularMomentum:rot(x.angularMomentum),orientation:q})));audit(r);audit(rr);near(r.relativeKineticJ,rr.relativeKineticJ);near(r.collectiveRotationJ,rr.collectiveRotationJ);rr.angularRadps.forEach((v,i)=>near(v,rot(r.angularRadps)[i]));
});
