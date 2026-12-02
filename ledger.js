import {SOLIDS,SPECIMEN_MASS_G as MASS_G,PROBE_HEAT_J as HEAT_J,REFERENCE_FLUID,validateFluid,designInputs,evaluateDesign,probeFluid} from './matter.js';
const clone=x=>JSON.parse(JSON.stringify(x));
const ensure=(v,m)=>{if(!v)throw new RangeError('HYDROS: '+m);};
const int=x=>Number.isSafeInteger(x)&&x>=0;
const sum=xs=>xs.reduce((a,b)=>a+b,0);
function freshCell(cell){const stock=SOLIDS.map(m=>cell.materials&(1<<m.bit)?24000:0);return {initialG:stock.slice(),stockG:stock,spentG:stock.map(()=>0),heatInitialJ:120000,heatRemainingJ:120000,heatSpentJ:0,specimens:0,fluid:validateFluid(REFERENCE_FLUID)};}

/** Synchronous local physics port. No knowledge of agents, policies or ZETA. */
export class HydrosMatter {
 #cells; #terrain;
 constructor(terrain){ensure(Array.isArray(terrain)&&terrain.length>0&&terrain.every(c=>c&&int(c.materials)&&c.materials<=63),'terrain masks');this.#terrain=terrain.map(c=>({materials:c.materials}));this.#cells=this.#terrain.map(freshCell);}
 #cell(id){ensure(int(id)&&id<this.#cells.length,'cell');return this.#cells[id];}
 get cellCount(){return this.#cells.length;}
 cellReport(id){return clone(this.#cell(id));}
 snapshot(){return clone(this.#cells);}
 static restore(terrain,cells){const h=new HydrosMatter(terrain);h.#cells=clone(cells);h.assert();return h;}
 availableMaterials(id){return this.#cell(id).stockG.flatMap((g,i)=>g>0?[i]:[]);}
 setFluid(id,fluid){const c=this.#cell(id);c.fluid=validateFluid(fluid);}
 /** A rejected experiment leaves all physical balances unchanged. */
 experiment(id,design){const c=this.#cell(id),inputs=designInputs(design);if(c.heatRemainingJ<HEAT_J||inputs.some((g,i)=>g>c.stockG[i]))return {status:'exhausted'};
  const specimen=evaluateDesign(design),fluidProbe=probeFluid(specimen,c.fluid);
  for(let i=0;i<inputs.length;i++){c.stockG[i]-=inputs[i];c.spentG[i]+=inputs[i];}c.heatRemainingJ-=HEAT_J;c.heatSpentJ+=HEAT_J;c.specimens++;
  return {status:'completed',specimen,fluidProbe};}
 report(){return {stockG:sum(this.#cells.map(c=>sum(c.stockG))),spentG:sum(this.#cells.map(c=>sum(c.spentG))),heatSpentJ:sum(this.#cells.map(c=>c.heatSpentJ))};}
 assert(){ensure(Array.isArray(this.#cells)&&this.#cells.length===this.#terrain.length,'checkpoint dimensions');let count=0;const globalSpent=Array(SOLIDS.length).fill(0);
 for(const [i,c] of this.#cells.entries()){const expected=freshCell(this.#terrain[i]);ensure(Array.isArray(c.initialG)&&c.initialG.length===4&&Array.isArray(c.stockG)&&c.stockG.length===4&&Array.isArray(c.spentG)&&c.spentG.length===4,'stock shape');for(let j=0;j<4;j++){ensure(c.initialG[j]===expected.initialG[j]&&int(c.stockG[j])&&int(c.spentG[j])&&c.stockG[j]+c.spentG[j]===c.initialG[j],'mass balance');globalSpent[j]+=c.spentG[j];}ensure(int(c.specimens)&&sum(c.spentG)===c.specimens*MASS_G&&c.heatInitialJ===expected.heatInitialJ&&int(c.heatRemainingJ)&&int(c.heatSpentJ)&&c.heatSpentJ===c.specimens*HEAT_J&&c.heatRemainingJ+c.heatSpentJ===c.heatInitialJ,'energy or specimen ledger');validateFluid(c.fluid);count+=c.specimens;}
 return {count,globalSpent};}
}
