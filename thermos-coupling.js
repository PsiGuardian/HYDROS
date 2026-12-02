import {HydrosThermos} from './thermos.js';
import {HydrosFluids} from './fluids.js';
import {HydrosMechanics} from './mechanics.js';
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS thermal coupling: '+m)};
/** Functional transaction: original snapshots untouched. Host commits the returned pair together.
 * FLUIDS velocity held at beginning of interval, dissipation deposited at end uniformly.
 * No thermal feedback. Mechanical damping thermalization is an explicit modelling assumption.
 */
function advance(pair,duration,options,kind){
 const thermal=HydrosThermos.restore(pair.thermal),physical=(kind==='fluid'?HydrosFluids:HydrosMechanics).restore(pair[kind]);
 const t0=thermal.report(),p0=physical.report();check(Math.abs(t0.time-p0.time)<=64*Number.EPSILON*Math.max(1,t0.time,p0.time),'clocks differ');
 if(kind==='fluid'){const s=physical.snapshot();for(const k of ['nx','ny','lengthX','lengthY','depth'])check(t0.grid[k]===p0.grid[k],'grid mismatch '+k);check(t0.boundary==='periodic'&&pair.thermal.config.density.every(x=>x===p0.density),'thermal fluid density/boundary mismatch');thermal.setVelocity(s.state.u,s.state.v)}
 physical.step(duration,options.physical);thermal.step(duration,options.thermal);const p1=physical.report(),before=kind==='fluid'?p0.energy.viscousDissipation:p0.energy.dissipation,after=kind==='fluid'?p1.energy.viscousDissipation:p1.energy.dissipation,heat=after-before;check(Number.isFinite(heat)&&heat>=0,'invalid dissipation increment');
 const n=t0.grid.nx*t0.grid.ny;thermal.addRecoveredHeat(Array(n).fill(heat/n));const t1=thermal.report();check(Math.abs(t1.time-p1.time)<=64*Number.EPSILON*Math.max(1,t1.time,p1.time),'clocks differ after step');
 const energyKey=kind==='fluid'?'kinetic':'mechanical',externalWork=p1.energy.externalWork-p0.energy.externalWork,thermalExternal=t1.energy.sourceHeat-t0.energy.sourceHeat+t1.energy.boundaryHeat-t0.energy.boundaryHeat;
 return {[kind]:physical.snapshot(),thermal:thermal.snapshot(),report:{physical:p1,thermal:t1,transferredHeat:heat,combinedResidual:(p1.energy[energyKey]-p0.energy[energyKey])+(t1.energy.thermal-t0.energy.thermal)-externalWork-thermalExternal}};
}
export function advanceThermoFluid(pair,duration,options={}){return advance(pair,duration,options,'fluid')}
export function advanceThermoMechanics(pair,duration,options={}){return advance(pair,duration,options,'mechanics')}
