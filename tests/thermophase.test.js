import test from 'node:test';
import assert from 'node:assert/strict';
import {thermophasePort as p} from '../index.js';
const material={meltingK:200,boilingK:400,cpSolidJKgK:1000,cpLiquidJKgK:2000,cpVapourJKgK:1500,fusionJkg:100000,vaporizationJkg:500000};
test('thermophase: sensible heating, two latent plateaus and reversible energy',()=>{let s=p.create({massG:1000,enthalpyJ:200000,material});assert.equal(s.temperatureK,200);s=p.exchange(s,50000).state;assert.deepEqual(s.fractions,[.5,.5,0]);assert.equal(s.temperatureK,200);s=p.exchange(s,250000).state;assert.equal(s.temperatureK,300);s=p.exchange(s,450000).state;assert.equal(s.temperatureK,400);assert.deepEqual(s.fractions,[0,.5,.5]);const o=p.exchange(s,-750000);assert.equal(o.state.enthalpyJ,200000);assert.equal(o.energyResidualJ,0);assert.equal(o.state.massG,1000);});
test('thermophase: invalid negative enthalpy refused',()=>{const s=p.create({massG:1000,enthalpyJ:1,material});assert.throws(()=>p.exchange(s,-2),/state/);});
