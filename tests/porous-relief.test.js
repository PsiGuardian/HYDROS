import test from 'node:test'
import assert from 'node:assert/strict'
import {stepPorousRelief as step} from '../porous-relief.js'
import {loadCapability, manifest} from '../plugin.js'
const p={width:3,pitchM:.25,bulkKgM3:1500,liquidKgM3:1000,porosity:.4,slope:.6,intakeMps:0,mobility:5,dt:.1}
const cell=(solidG=18750,liquidG=0,boundG=0)=>({baseM:-.2,solidG,liquidG,boundG})
test('ABI and no wrap across rows',async()=>{
 assert.equal(await loadCapability('porous-relief.stepPorousRelief'),step)
 assert.ok(manifest.vendorFiles.includes('porous-relief.js'))
 const a=[cell(),cell(),cell(18750,500),cell(),cell(),cell()]
 assert.equal(step(a,p).cells[3].liquidG,0)
 assert.equal(a[2].liquidG,500)
})
test('water trapped then released by a cut, no uphill leakage',()=>{
 const a=[cell(16000,500),cell(),cell(14000)]
 assert.equal(step(a,p).runoffG,0)
 a[1].solidG=15000
 assert.equal(step(a,p).cells[2].liquidG,500)
})
test('saturation, excess and dry failure',()=>{
 const a=[cell(18750,6000),cell(),cell()]
 const b=step(a,{...p,intakeMps:1})
 assert.equal(b.cells[0].boundG,5000)
 assert.ok(b.runoffG>0)
 assert.ok(step([cell(36000),cell(),cell()],p).slidG>0)
 assert.throws(()=>step(a,{...p,dt:NaN}))
 assert.throws(()=>step([cell(0,0,1),cell(),cell()],p))
})
test('81 cells, 1000 steps, closed boundaries',t=>{
 let a=Array.from({length:81},(_,i)=>cell(i%3*20000,(i*139)%3500))
 const total=k=>a.reduce((s,x)=>s+x[k],0)
 const m=total('solidG'),w=total('liquidG'),start=performance.now()
 for(let i=0;i<1000;i++)a=step(a,{...p,width:9,intakeMps:.0006,reverse:i%2}).cells
 t.diagnostic((performance.now()-start).toFixed(2)+' ms / 1000')
 assert.equal(total('solidG'),m);assert.equal(total('liquidG'),w)
 assert.ok(a.every(c=>c.liquidG>=c.boundG&&c.boundG>=0&&c.solidG>=0))
})
