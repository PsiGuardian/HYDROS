import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p,scalarDot3,wasmDot3Kernel,packDirectionalJacobian} from '../index.js';
import {createStabilitasFixture} from '../examples/stabilitas-fixture.js';
const strip=o=>{const x=structuredClone(o);delete x.report.execution;return x;};
test('CMP-02/07: native f64 directional Jacobian and wasm ordered dot product',()=>{
 assert.deepEqual(Array.from(packDirectionalJacobian([1,0,0],[0,1,0],[0,0,1])),[-0,-0,-1,-0,1,-0,0,0,1,1,0,0]);
 const wasm=wasmDot3Kernel();let seed=17;const rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return (seed/4294967296-.5)*1000;};
 for(let i=0;i<1000;i++){const a=[rand(),rand(),rand()],b=[rand(),rand(),rand()];assert.equal(wasm(...a,...b),scalarDot3(a,b));assert.equal(scalarDot3(a,b),a.reduce((s,x,k)=>s+x*b[k],0));}
});
test('CMP-01/03/05/07: compact scratch and directional mass cache preserve native articulated step',()=>{
 const s=createStabilitasFixture().event.mechanics,o={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,compiled:true,islands:true,exactSleep:true,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
 const a=p.step(s,o);for(const kernel of ['scalar','wasm']){const b=p.step(s,{...o,kernel});assert.deepEqual(strip(b),strip(a));assert.ok(b.report.execution.some(e=>e.compilation.compiledDirectionalRows>0));}
});
