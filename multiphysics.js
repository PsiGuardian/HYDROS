import {exchangeLumpedHeat} from './thermal-exchange.js';
import {HydrosFluids} from './fluids.js';
import {HydrosThermos} from './thermos.js';
import {HydrosStructure} from './structure.js';
export const MULTIPHYSICS_PORT_VERSION=1;
export const MULTIPHYSICS_LIMITS=Object.freeze({links:64,windows:128,work:16000000});
const check=(x,m)=>{if(!x)throw new RangeError('HYDROS multiphysics: '+m)};
const num=(x,min=-1e30,max=1e30)=>{check(Number.isFinite(x)&&x>=min&&x<=max,'number out of bounds');return x};
const obj=(x,keys)=>{check(x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>keys.includes(k)),'unexpected fields')};
const sum=a=>a.reduce((s,x)=>s+x,0), dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), clone=structuredClone;
const close=(a,b)=>Math.abs(a-b)<=1e-10*Math.max(1,Math.abs(a),Math.abs(b));
const clockClose=(a,b)=>Math.abs(a-b)<=64*Number.EPSILON*Math.max(1,Math.abs(a),Math.abs(b));
const integer=(x,min,max)=>{check(Number.isSafeInteger(x)&&x>=min&&x<=max,'integer out of bounds');return x};
const ledgerKeys=['dragHeat','viscousHeat','dampingHeat','solidToFluidHeat','fluidDragWork','solidDragWork','fluidExternalWork','solidExternalWork','thermalExternalHeat','fractureLoss','windows','fluidSteps','thermalSteps','solidSteps'];
const empty=()=>Object.fromEntries(ledgerKeys.map(k=>[k,0]));
function restoreParts(s){
 const f=HydrosFluids.restore(s.fluid),t=HydrosThermos.restore(s.thermal),b=HydrosStructure.restore(s.structure),fr=f.report(),tr=t.report(),br=b.report();
 check(clockClose(fr.time,tr.time)&&clockClose(fr.time,br.time),'clocks differ');
 for(const k of ['nx','ny','lengthX','lengthY','depth'])check(fr.grid[k]===tr.grid[k],'grid mismatch '+k);
 check(tr.boundary==='periodic'&&s.thermal.config.density.every(x=>x===fr.density)&&s.thermal.config.heatCapacity.every(x=>x===s.thermal.config.heatCapacity[0]),'requires matching constant-density/heat-capacity periodic fluid');
 return {f,t,b,fr,tr,br};
}
function normalizeLinks(links,s){
 check(Array.isArray(links)&&links.length<=MULTIPHYSICS_LIMITS.links,'link budget');const seen=new Set(),n=s.fluid.state.u.length;
 return Array.from(links,l=>{obj(l,['node','cell','drag','conductance','heatCapacity','temperature']);const node=integer(l.node,0,s.structure.config.nodes.length-1);check(!seen.has(node)&&!s.structure.config.nodes[node].fixed,'duplicate or fixed node');seen.add(node);return {node,cell:integer(l.cell,0,n-1),drag:num(l.drag??0,0,1e12),conductance:num(l.conductance??0,0,1e12),heatCapacity:num(l.heatCapacity,1e-9,1e15),temperature:num(l.temperature,0,1e9)}});
}
function normalizeViscosity(v){if(v===null)return null;obj(v,['reference','temperature','slope']);return {reference:num(v.reference,0,1e6),temperature:num(v.temperature,0,1e9),slope:num(v.slope,-10,10)}}
function solidEnergy(links,T){return num(sum(links.map((l,i)=>l.heatCapacity*T[i])),0)}
function energy(p,links,T){return {fluid:p.fr.energy.kinetic,solid:p.br.energy.mechanical,thermal:p.tr.energy.thermal,solidThermal:solidEnergy(links,T)}}
const total=e=>sum(Object.values(e));
function diagnostics(s,p){const e=energy(p,s.links,s.temperatures),L=s.ledger,external=L.fluidExternalWork+L.solidExternalWork+L.thermalExternalHeat;
 return {version:1,time:p.fr.time,energy:{...e,total:total(e),initial:total(s.initialEnergy),externalWorkAndHeat:external,fractureLoss:L.fractureLoss,residual:sum(Object.keys(e).map(k=>e[k]-s.initialEnergy[k]))-external+L.fractureLoss},mass:{fluid:p.fr.mass,solid:p.br.mass,total:p.fr.mass+p.br.mass},momentum:p.br.momentum.map((v,i)=>v+(p.fr.momentum[i]??0)),fluid:p.fr,thermal:p.tr,structure:p.br,solidTemperatures:s.temperatures.slice(),ledger:clone(L),model:'mean-mode-drag/local-heat/frozen-viscosity'};
}
/** Only snapshots from a common physical time. Thermal field is the same fluid, not additional mass. */
export function createMultiphysicsState({fluid,thermal,structure,links=[],viscosity=null}){
 const s=clone({fluid,thermal,structure}),p=restoreParts(s),ls=normalizeLinks(links,s),T=ls.map(l=>l.temperature);
 return {version:1,...s,links:ls,viscosity:normalizeViscosity(viscosity),temperatures:T,initialEnergy:energy(p,ls,T),ledger:empty(),origin:{fluidWork:p.fr.energy.externalWork,solidWork:p.br.energy.externalWork,thermalSource:p.tr.energy.sourceHeat,thermalBoundary:p.tr.energy.boundaryHeat,recovered:p.tr.energy.recoveredHeat,viscous:p.fr.energy.viscousDissipation,damping:p.br.energy.dampingLoss,fracture:p.br.energy.fractureLoss,fluidSteps:p.fr.steps,thermalSteps:p.tr.steps,solidSteps:p.br.steps}};
}
function validate(s){obj(s,['version','fluid','thermal','structure','links','viscosity','temperatures','initialEnergy','ledger','origin']);check(s.version===1,'version');const p=restoreParts(s);normalizeLinks(s.links,s);normalizeViscosity(s.viscosity);check(Array.isArray(s.temperatures)&&s.temperatures.length===s.links.length,'solid temperatures');s.temperatures.forEach(x=>num(x,0,1e9));const L=s.ledger,O=s.origin;obj(L,ledgerKeys);for(const k of ledgerKeys){num(L[k],['solidToFluidHeat','fluidDragWork','solidDragWork','fluidExternalWork','solidExternalWork','thermalExternalHeat'].includes(k)?-1e30:0);if(k.endsWith('Steps')||k==='windows')integer(L[k],0,Number.MAX_SAFE_INTEGER)}
 const keys=['fluid','solid','thermal','solidThermal'];obj(s.initialEnergy,keys);keys.forEach(k=>num(s.initialEnergy[k],0));
 const originKeys=['fluidWork','solidWork','thermalSource','thermalBoundary','recovered','viscous','damping','fracture','fluidSteps','thermalSteps','solidSteps'];obj(O,originKeys);originKeys.forEach(k=>num(O[k]));
 const eq=(a,b)=>check(close(a,b),'ledger mismatch');eq(p.fr.energy.externalWork,O.fluidWork+L.fluidExternalWork+L.fluidDragWork);eq(p.br.energy.externalWork,O.solidWork+L.solidExternalWork+L.solidDragWork);eq(p.tr.energy.sourceHeat+p.tr.energy.boundaryHeat,O.thermalSource+O.thermalBoundary+L.thermalExternalHeat+L.solidToFluidHeat);eq(p.tr.energy.recoveredHeat,O.recovered+L.dragHeat+L.viscousHeat+L.dampingHeat);eq(p.fr.energy.viscousDissipation,O.viscous+L.viscousHeat);eq(p.br.energy.dampingLoss,O.damping+L.dampingHeat);eq(p.br.energy.fractureLoss,O.fracture+L.fractureLoss);eq(p.fr.steps,O.fluidSteps+L.fluidSteps);eq(p.tr.steps,O.thermalSteps+L.thermalSteps);eq(p.br.steps,O.solidSteps+L.solidSteps);eq(L.fluidDragWork+L.solidDragWork,-L.dragHeat);eq(solidEnergy(s.links,s.temperatures),s.initialEnergy.solidThermal-L.solidToFluidHeat);return p;
}
export function multiphysicsReport(s){return diagnostics(s,validate(s))}
// Exact solution of two lumped velocities under reciprocal linear drag.
// A uniform MAC shift is discretely solenoidal and changes only the mean mode.
function exchange(s,h,M,C){const L=s.ledger,fs=s.fluid.state,bs=s.structure.state,ts=s.thermal.state,n=fs.u.length;let mean=[sum(fs.u)/n,sum(fs.v)/n],shift=[0,0],dragHeat=0;
 for(let i=0;i<s.links.length;i++){const l=s.links[i],m=s.structure.config.nodes[l.node].mass,v=bs.v[l.node];if(l.drag>0){const r=[v[0]-mean[0],v[1]-mean[1]],mu=1/(1/m+1/M),rate=l.drag*h/mu,a=-Math.expm1(-rate),J=r.map(x=>mu*a*x),Q=.5*mu*dot(r,r)*(-Math.expm1(-2*rate));const wf=dot(mean,J)+dot(J,J)/(2*M),wb=-dot(v.slice(0,2),J)+dot(J,J)/(2*m);for(let k=0;k<2;k++){const d=J[k]/M;shift[k]+=d;mean[k]+=d;v[k]-=J[k]/m}fs.work+=wf;bs.externalWork+=wb;L.fluidDragWork+=wf;L.solidDragWork+=wb;dragHeat+=Q}
  if(l.conductance>0){const r=exchangeLumpedHeat({temperatureAK:s.temperatures[i],temperatureBK:ts.temperature[l.cell],capacityAJperK:l.heatCapacity,capacityBJperK:C,conductanceWperK:l.conductance,durationS:h}),Q=r.heatFromAToBJ;s.temperatures[i]=r.temperatureAK;ts.temperature[l.cell]=r.temperatureBK;ts.sourceHeat+=Q;L.solidToFluidHeat+=Q}
 }
 if(shift[0]!==0)fs.u=fs.u.map(x=>x+shift[0]);if(shift[1]!==0)fs.v=fs.v.map(x=>x+shift[1]);
 if(dragHeat>0){ts.temperature=ts.temperature.map(x=>x+dragHeat/(n*C));ts.recoveredHeat+=dragHeat;L.dragHeat+=dragHeat}
}
/** Functional, bounded transaction. No mutation of input, no partial result on failure. */
export function advanceMultiphysics(state,duration,options={}){
 obj(options,['maxWindow','fluidMaxDt','thermalMaxDt','solidMaxDt']);num(duration,Number.MIN_VALUE,1e6);const window=num(options.maxWindow??.05,Number.MIN_VALUE,1e6),count=Math.ceil(duration/window);integer(count,1,MULTIPHYSICS_LIMITS.windows);for(const k of ['fluidMaxDt','thermalMaxDt','solidMaxDt'])if(options[k]!==undefined)num(options[k],Number.MIN_VALUE,1e6);
 const s=clone(state),p0=validate(s),M=p0.fr.mass,n=s.fluid.state.u.length,C=p0.tr.heatCapacity/n,L=s.ledger,initialTime=p0.fr.time;let work=0;
 for(let j=0;j<count;j++){const h=duration/count;check(initialTime+(j+1)*h>initialTime+j*h,'clock resolution');exchange(s,h/2,M,C);
  if(s.viscosity){const v=s.viscosity,mean=sum(s.thermal.state.temperature)/n,exponent=v.slope*(mean-v.temperature);num(exponent,-60,60);s.fluid.config.viscosity=num(v.reference*Math.exp(exponent),0,1e6)}
  const {f,t,b,fr,tr,br}=restoreParts(s),start=s.fluid.state;
  const f1=f.step(h,{maxDt:Math.min(h,options.fluidMaxDt??h)}).report;b.advance(h,{maxStep:Math.min(s.structure.config.maxStep,options.solidMaxDt??s.structure.config.maxStep)});
  const fs=f.snapshot(),b1=b.report();t.setVelocity(start.u.map((v,i)=>(v+fs.state.u[i])/2),start.v.map((v,i)=>(v+fs.state.v[i])/2));const t1=t.step(h,{maxDt:Math.min(h,options.thermalMaxDt??h)}).report;
  const qv=num(f1.energy.viscousDissipation-fr.energy.viscousDissipation,0),qd=num(b1.energy.dampingLoss-br.energy.dampingLoss,0);if(qv+qd>0)t.addRecoveredHeat(Array(n).fill((qv+qd)/n));
  L.viscousHeat+=qv;L.dampingHeat+=qd;L.fractureLoss+=num(b1.energy.fractureLoss-br.energy.fractureLoss,0);L.fluidExternalWork+=f1.energy.externalWork-fr.energy.externalWork;L.solidExternalWork+=b1.energy.externalWork-br.energy.externalWork;L.thermalExternalHeat+=t1.energy.sourceHeat-tr.energy.sourceHeat+t1.energy.boundaryHeat-tr.energy.boundaryHeat;
  const df=f1.steps-fr.steps,dt=t1.steps-tr.steps,db=b1.steps-br.steps;work+=n*(df+dt)+(s.structure.config.nodes.length+s.structure.config.bars.length+s.structure.config.hinges.length+s.structure.config.contactPairs.length+s.structure.config.planes.reduce((a,p)=>a+p.nodes.length,0))*db;check(work<=MULTIPHYSICS_LIMITS.work,'aggregate work budget');L.fluidSteps+=df;L.thermalSteps+=dt;L.solidSteps+=db;L.windows++;
  s.fluid=fs;s.thermal=t.snapshot();s.structure=b.snapshot();exchange(s,h/2,M,C);s.thermal.state.u=s.fluid.state.u.slice();s.thermal.state.v=s.fluid.state.v.slice();
 }
 const p=validate(s);check(clockClose(p.fr.time,initialTime+duration),'end clock');return {state:s,report:diagnostics(s,p),work};
}
/** Reversible small-strain thermoelastic constitutive cell, prescribed extension.
 * Helmholtz F= k q²/2 - k b q (T-Tref)+C(T-Tref-T ln(T/Tref)).
 * Entropy S=k b q+C ln(T/Tref), U=k q²/2+k b q Tref+C(T-Tref).
 * Adiabatic strain changes: entropy constant; work equals U increment.
 * This is a material-point experiment, not a dynamic STRUCTURE bar integration.
 */
export function thermoelasticCell(config,{extension,heat=0}={}){
 obj(config,['stiffness','expansion','heatCapacity','referenceTemperature','extension','temperature']);const k=num(config.stiffness,0,1e15),b=num(config.expansion,-1e6,1e6),C=num(config.heatCapacity,1e-9,1e15),Tref=num(config.referenceTemperature,1e-9,1e9),q0=num(config.extension,-1e6,1e6),T0=num(config.temperature,1e-9,1e9),q=num(extension??q0,-1e6,1e6),Q=num(heat);
 const exponent=num(-k*b*(q-q0)/C,-60,60),dT=T0*Math.expm1(exponent),Ta=num(T0*Math.exp(exponent),1e-9,1e9),T=num(Ta+Q/C,1e-9,1e9),work=num(.5*k*(q-q0)*(q+q0)+k*b*Tref*(q-q0)+C*dT);
 return {extension:q,temperature:T,force:num(k*(q-b*(T-Tref))),work,heat:Q,entropyChange:num(C*Math.log1p(Q/(C*Ta))),adiabaticTemperature:Ta,internalEnergyChange:num(.5*k*(q-q0)*(q+q0)+k*b*Tref*(q-q0)+C*(T-T0))};
}
