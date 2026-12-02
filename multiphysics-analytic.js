/** Opt-in exact continuous solution for a closed uniform fluid and one freely moving solid.
 * Does not synthesize numerical solver snapshots or claim equality with the split drift.
 */
import {multiphysicsReport} from './multiphysics.js';
const require=(x,m)=>{if(!x)throw new RangeError('HYDROS analytic multiphysics: '+m)};
const uniform=a=>a.every(x=>x===a[0]),zero=a=>a.every(x=>x===0),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
export function compileUniformDrag(state,horizon=100){
 require(Number.isFinite(horizon)&&horizon>0&&horizon<=1e6,'horizon');
 const r=multiphysicsReport(state),s=structuredClone(state),f=s.fluid.state,t=s.thermal.state,b=s.structure.config,bs=s.structure.state,l=s.links[0];
 require(s.links.length===1&&b.nodes.length===1&&!b.nodes[0].fixed&&l.node===0,'one free linked node required');
 require(!b.bars.length&&!b.hinges.length&&!b.contactPairs.length&&!b.planes.length&&b.damping===0&&zero(b.gravity)&&zero(bs.loads[0])&&zero(f.acceleration),'external forces or mechanical interactions');
 require(uniform(f.u)&&uniform(f.v)&&uniform(t.temperature)&&zero(t.power)&&zero(t.boundaryFlux)&&l.conductance===0&&s.viscosity===null,'nonuniform field, heat exchange or viscosity feedback');
 const m=b.nodes[0].mass,M=r.mass.fluid,C=r.thermal.heatCapacity,mu=1/(1/m+1/M),rate=l.drag/mu;
 const v0=bs.v[0].slice(),x0=bs.x[0].slice(),U0=[f.u[0],f.v[0]],relative=v0.slice(0,2).map((v,i)=>v-U0[i]),center=U0.map((v,i)=>v+m/(m+M)*relative[i]);
 const solidWeight=M/(m+M),fluidWeight=m/(m+M),T0=t.temperature[0],solidTemperature=s.temperatures[0],time0=f.time;
 const initialK=.5*m*dot(v0,v0)+.5*M*dot(U0,U0),initialThermal=C*T0;
 require([m,M,C,mu,rate,initialK,initialThermal].every(Number.isFinite)&&M>0&&C>0&&mu>0&&rate>=0&&time0+horizon>time0,'invalid compiled coefficients');
 // Conservative envelope over the full horizon, not just queried endpoints.
 const maxV=v0.slice(0,2).map((v,i)=>Math.max(Math.abs(v),Math.abs(center[i])));maxV.push(Math.abs(v0[2]));
 require(maxV.every((v,i)=>v<=1e15&&Math.abs(x0[i])+v*horizon<=1e15)&&U0.every((v,i)=>Math.max(Math.abs(v),Math.abs(center[i]))<=1e9),'trajectory bounds');
 const maxHeat=.5*mu*dot(relative,relative);require(Number.isFinite(maxHeat)&&T0+maxHeat/C<=1e9,'temperature envelope');
 const sample=elapsed=>{
  require(Number.isFinite(elapsed)&&elapsed>=0&&elapsed<=horizon,'outside compiled horizon');
  // expm1 avoids cancellation; use elapsed for the zero-drag limit.
  const z=rate*elapsed,a=-Math.expm1(-z),integral=z===0?elapsed:elapsed*(a/z);
  const velocity=v0.slice(0,2).map((v,i)=>v-solidWeight*relative[i]*a);velocity.push(v0[2]);
  const fluidVelocity=U0.map((v,i)=>v+fluidWeight*relative[i]*a);
  const position=x0.map((x,i)=>x+(i===2?v0[2]*elapsed:center[i]*elapsed+solidWeight*relative[i]*integral));
  const dragHeat=maxHeat*(-Math.expm1(-2*rate*elapsed)),temperature=T0+dragHeat/C;
  const kinetic=.5*m*dot(velocity,velocity)+.5*M*dot(fluidVelocity,fluidVelocity);
  return {version:1,time:time0+elapsed,elapsed,position,velocity,fluidVelocity,fluidTemperature:temperature,solidTemperature,dragHeat,momentum:velocity.map((v,i)=>m*v+(i<2?M*fluidVelocity[i]:0)),mass:m+M,energy:{kinetic,thermal:C*temperature,kineticResidual:kinetic-initialK+dragHeat,residual:kinetic-initialK+(C*temperature-initialThermal)},model:'continuous uniform mean-mode drag; no numerical snapshot'};
 };
 return Object.freeze({version:1,horizon,time0,sample,checkpoint:()=>({version:1,origin:structuredClone(s),horizon})});
}
export function restoreUniformDrag(checkpoint){require(checkpoint?.version===1,'checkpoint version');return compileUniformDrag(checkpoint.origin,checkpoint.horizon)}
