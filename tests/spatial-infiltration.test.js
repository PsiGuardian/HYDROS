import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,spatialMatterPort as p} from '../index.js';
test('spatial matter: reduced Darcy infiltration preserves constituent mass and fills finite pore volume',()=>{const r=new HydrosMaterials();for(const id of ['s','l'])r.registerSubstance({id,revision:1,properties:{density:{value:1000,status:'estimated',source:'fixture'}},provenance:{kind:'test',source:'fixture'}});
 const s=p.create({registry:r.snapshot(),materials:['s','l'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:[{id:'reservoir',kind:'vessel',positionM:[0,1,0],areaM2:1,capacityM3:1,porosity:0,grams:[[0,0,0],[0,10000,0]]},{id:'bed',kind:'bed',positionM:[0,0,0],areaM2:1,capacityM3:1,porosity:.5,grams:[[1000,0,0],[0,0,0]]}],actors:[],heatUJ:0,gravityMps2:10,handlingUJPerG:0,excavationUJPerG:0,compactionPa:0});
 const o=p.step(s,{id:'i',kind:'infiltrate',expectedRevision:0,from:'reservoir',to:'bed',constituent:1,permeabilityM2:1e-8,viscosityPaS:.001,areaM2:1,pathLengthM:1,durationS:10});
 assert.equal(o.receipt.grams,1000);assert.equal(p.observe(o.state,'bed').saturation,1);assert.deepEqual(p.audit(o.state).constituentG,[1000,10000]);});
