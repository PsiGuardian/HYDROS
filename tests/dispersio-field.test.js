import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosVelocityField as F} from '../dispersio-field.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
const near=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<=tol*Math.max(1,Math.abs(a),Math.abs(b)),`${a} != ${b}`);
const compare=(a,b,tol)=>{for(const k of Object.keys(a)){if(Array.isArray(a[k]))a[k].forEach((v,i)=>near(v,b[k][i],tol));else near(a[k],b[k],tol);}};
test('ELECTIO: dense local updates and centred moments agree with scan',()=>{
 const n=8,a=Float64Array.from({length:3*n**3},(_,i)=>Math.sin(i)*3),f=new F({size:n,massPerCell:.5,velocities:a});assert.equal(f.workReport().mode,'dense');
 for(let i=0;i<100;i++){const x=i%8,y=i*3%8,z=Math.floor(i/8)%8,v=[i,-i,i/2];assert.ok(f.setVelocity(x,y,z,v)<=5);a.set(v,3*((z*n+y)*n+x));compare(f.report(),M.fromSamples(a,.5).report());}
 assert.deepEqual(f.snapshot(),a);
});
test('ELECTIO: centred moments retain dispersion at large common offset',()=>{
 const f=new F({size:4,mode:'dense',velocities:Float64Array.from({length:192},(_,i)=>i%3===0?1e12:0)});f.setVelocity(0,0,0,[1e12+8,0,0]);near(f.report().unresolvedKineticJ,31.5,1e-4);f.setVelocity(0,0,0,[1e12,0,0]);assert.equal(f.report().unresolvedKineticJ,0);
});
test('ELECTIO: conversions preserve exact samples including signed zero and moments',()=>{
 const f=new F({size:8});assert.equal(f.workReport().mode,'tree');f.setVelocity(4,5,6,[-0,2,3]);const a=f.snapshot(),r=f.report();assert.equal(f.workReport().leaves,22);for(const mode of ['dense','tree','dense']){assert.equal(f.convert(mode),true);assert.deepEqual(f.snapshot(),a);compare(f.report(),r);assert.ok(Object.is(f.sampleCell(4,5,6)[0],-0));}assert.equal(f.convert('dense'),false);
});
test('ELECTIO: cost admission includes conversion and margin',()=>{
 const f=new F({size:4});const args={mode:'dense',horizon:10,currentCost:5,candidateCost:2,conversionCost:20};assert.equal(f.select({...args,margin:10}).switched,false);assert.equal(f.select({...args,margin:9}).switched,true);assert.equal(f.workReport().mode,'dense');assert.throws(()=>f.select({...args,horizon:-1}),RangeError);
});
test('ELECTIO: invalid edit is atomic and input is detached',()=>{
 const a=new Float64Array(192);const f=new F({size:4,velocities:a});a[0]=42;const before=f.snapshot(),r=f.report();assert.throws(()=>f.setVelocity(0,0,0,[1e200,0,0]),RangeError);assert.deepEqual(f.snapshot(),before);assert.deepEqual(f.report(),r);assert.throws(()=>f.convert('invalid'),RangeError);assert.throws(()=>new F({size:4,velocities:Array(192).fill(NaN)}),RangeError);
});
