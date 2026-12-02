import test from 'node:test';
import assert from 'node:assert/strict';
import {createMetabolicField,initializeBiosphere,assertBiosphere} from '../metabolism.js';
import {prepare,sitesFor} from '../natura.js';
import {edibleTissuePort as p} from '../natura-tissue.js';
const grid={width:12,height:12};
test('finite edible mass: plant uptake, carcass, localized consumption and no double debit',()=>{
 const cells=Array.from({length:144},(_,id)=>({id,water:10,waterCapacity:10,food:10,capacity:10,regen:1,materials:1}));prepare(cells,grid);const f=createMetabolicField(cells);initializeBiosphere(f);const site=sitesFor(f,grid).find(x=>x.kind==='food');
 p.initialize(f,[{id:1,species:'bird',grams:300},{id:2,species:'wolf',grams:2000}]);
 const before=f.cells[site.cell].food.availableG;assert.equal(p.feedPlant(f,1,site.cell,100),100);assert.equal(f.cells[site.cell].food.availableG,before-100);assert.equal(f.edibleTissue.living[1].grams,320);assert.throws(()=>p.feedPlant(f,2,site.cell,100),/carnivore/);
 assert.equal(p.death(f,grid,1,site),true);assert.equal(p.death(f,grid,1,site),false);assert.equal(p.eat(f,grid,2,{x:site.x+3,z:site.z},1,200),0);assert.equal(p.eat(f,grid,2,site,1,200),200);assert.equal(p.eat(f,grid,2,site,1,200),120);assert.equal(p.eat(f,grid,2,site,1,200),0);
 assert.equal(f.cells[site.cell].food.availableG,before-100);assert.equal(f.edibleTissue.carcasses[1].grams,0);assert.equal(f.edibleTissue.meatEatenG,320);assert.equal(f.edibleTissue.metabolizedG,256);p.birth(f,3,'wolf');assert.equal(f.edibleTissue.living[3].grams,0);assertBiosphere(f);const lineage=[{id:1,species:'bird',death:1},{id:2,species:'wolf',death:null},{id:3,species:'wolf',death:null}];assert.ok(p.assert(f,grid,lineage));const bad=structuredClone(f);bad.edibleTissue.living[2].grams++;assert.throws(()=>p.assert(bad,grid,lineage),/mass balance/);
});
