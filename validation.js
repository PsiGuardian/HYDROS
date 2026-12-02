/** Independent recomputation of selected physical observables from validated raw snapshots. */
import {multiphysicsReport} from './multiphysics.js';
import {HydrosMatter} from './ledger.js';
import {HydrosMechanics} from './mechanics.js';
import {HydrosTransformation} from './transformation.js';
export const VALIDATION_PORT_VERSION=1;
const sum=a=>a.reduce((s,x)=>s+x,0),dot=(a,b)=>sum(a.map((x,i)=>x*b[i])),sub=(a,b)=>a.map((x,i)=>x-b[i]),norm=a=>Math.hypot(...a);
const require=(x,m)=>{if(!x)throw new RangeError('HYDROS validation: '+m)};
function observations(s){
 const f=s.fluid.config,fs=s.fluid.state,t=s.thermal.config,ts=s.thermal.state,b=s.structure.config,bs=s.structure.state;
 const n=f.nx*f.ny,dx=f.lengthX/f.nx,dy=f.lengthY/f.ny,vol=dx*dy*f.depth,dm=f.density*vol;
 let fluid=0,thermal=0,divergence=0,scale=1,thermalMass=0;
 for(let y=0;y<f.ny;y++)for(let x=0;x<f.nx;x++){
  const i=y*f.nx+x,w=y*f.nx+(x+f.nx-1)%f.nx,d=((y+f.ny-1)%f.ny)*f.nx+x;
  fluid+=.5*dm*(fs.u[i]**2+fs.v[i]**2);thermal+=vol*t.density[i]*t.heatCapacity[i]*ts.temperature[i];thermalMass+=vol*t.density[i];
  divergence=Math.max(divergence,Math.abs((fs.u[i]-fs.u[w])/dx+(fs.v[i]-fs.v[d])/dy));scale=Math.max(scale,Math.abs(fs.u[i])/dx+Math.abs(fs.v[i])/dy);
 }
 const kinetic=sum(b.nodes.map((node,i)=>.5*node.mass*dot(bs.v[i],bs.v[i]))),edges=new Map(),key=(a,b)=>a<b?`${a}:${b}`:`${b}:${a}`;
 let axial=0,bending=0,contact=0;
 b.bars.forEach((bar,i)=>{edges.set(key(bar.a,bar.b),i);if(bs.brokenAt[i]===null){const L=norm(sub(b.nodes[bar.a].position,b.nodes[bar.b].position)),l=norm(sub(bs.x[bar.a],bs.x[bar.b]));axial+=.5*bar.young*bar.area/L*(l-L)**2}});
 for(const h of b.hinges)if(bs.brokenAt[edges.get(key(h.a,h.b))]===null&&bs.brokenAt[edges.get(key(h.b,h.c))]===null){const a=sub(bs.x[h.b],bs.x[h.a]),c=sub(bs.x[h.c],bs.x[h.b]);bending+=h.rigidity*(1-Math.max(-1,Math.min(1,dot(a,c)/(norm(a)*norm(c)))))}
 for(const p of b.contactPairs){const d=Math.max(0,b.nodes[p.a].radius+b.nodes[p.b].radius-norm(sub(bs.x[p.a],bs.x[p.b])));contact+=.5*p.stiffness*d*d}
 for(const p of b.planes)for(const i of p.nodes){const d=Math.max(0,b.nodes[i].radius+p.offset-dot(bs.x[i],p.normal));contact+=.5*p.stiffness*d*d}
 const solid=kinetic+axial+bending+contact,solidThermal=sum(s.links.map((l,i)=>l.heatCapacity*s.temperatures[i]));
 const momentum=[0,1,2].map(j=>sum(b.nodes.map((a,i)=>a.mass*bs.v[i][j]))+(j<2?dm*sum(j===0?fs.u:fs.v):0));
 return {energy:{fluid,solid,thermal,solidThermal},mechanical:{kinetic,axial,bending,contact},mass:{fluid:dm*n,solid:sum(b.nodes.map(a=>a.mass)),thermal:thermalMass},momentum,divergence,divergenceScale:scale};
}
/** Tolerances are diagnostic requirements, not proofs; absolute energy and momentum bounds supplied by caller. */
export function auditMultiphysics(state,{energyTolerance=1e-4,divergenceTolerance=1e-10}={}){
 require(Number.isFinite(energyTolerance)&&energyTolerance>=0&&Number.isFinite(divergenceTolerance)&&divergenceTolerance>=0,'tolerance');
 const r=multiphysicsReport(state),a=observations(state),L=state.ledger;
 const residual=sum(Object.keys(a.energy).map(k=>a.energy[k]-state.initialEnergy[k]))-L.fluidExternalWork-L.solidExternalWork-L.thermalExternalHeat+L.fractureLoss;
 const comparisons=[...Object.keys(a.energy).map(k=>[a.energy[k],r.energy[k]]),...Object.keys(a.mechanical).map(k=>[a.mechanical[k],r.structure.energy[k]]),[a.mass.fluid,r.mass.fluid],[a.mass.solid,r.mass.solid],[a.mass.thermal,r.thermal.mass],...a.momentum.map((v,i)=>[v,r.momentum[i]]),[a.divergence,r.fluid.divergence.max]];
 const maxRelativeDisagreement=Math.max(...comparisons.map(([x,y])=>Math.abs(x-y)/Math.max(1,Math.abs(x),Math.abs(y))));
 const checks={finite:[...Object.values(a.energy),...Object.values(a.mechanical),...Object.values(a.mass),...a.momentum,residual,a.divergence].every(Number.isFinite),observables:maxRelativeDisagreement<=1e-10,energy:Math.abs(residual)<=energyTolerance,divergence:a.divergence<=divergenceTolerance*a.divergenceScale};
 return {version:1,pass:Object.values(checks).every(Boolean),checks,observations:a,residual,reportedResidual:r.energy.residual,maxRelativeDisagreement,tolerances:{energyTolerance,divergenceTolerance},scope:'snapshot observables and epoch ledger; not a history proof'};
}
/** Compare a closed interval with a user-supplied reference, independently of cumulative report values. */
export function auditClosedInterval(before,after,{energyTolerance=1e-4,momentumTolerance=1e-9}={}){
 require(Number.isFinite(momentumTolerance)&&momentumTolerance>=0,'momentum tolerance');
 const a=auditMultiphysics(before,{energyTolerance}),b=auditMultiphysics(after,{energyTolerance});
 const A=a.observations,B=b.observations;
 const external=['fluidExternalWork','solidExternalWork','thermalExternalHeat'].map(k=>after.ledger[k]-before.ledger[k]);
 const fracture=after.ledger.fractureLoss-before.ledger.fractureLoss;
 const energyDelta=sum(Object.keys(A.energy).map(k=>B.energy[k]-A.energy[k])),residual=energyDelta-sum(external)+fracture;
 const momentumDelta=sub(B.momentum,A.momentum),massDelta=sub([B.mass.fluid,B.mass.solid,B.mass.thermal],[A.mass.fluid,A.mass.solid,A.mass.thermal]);
 // Declared interval must have no external work or heat, support, or forces at either endpoint. Not history authentication.
 const closed=[before,after].every(s=>s.structure.config.nodes.every(n=>!n.fixed)&&!s.structure.config.planes.length&&s.structure.state.loads.flat().every(x=>x===0)&&s.structure.config.gravity.every(x=>x===0)&&s.fluid.state.acceleration.every(x=>x===0)&&s.thermal.state.power.every(x=>x===0)&&s.thermal.state.boundaryFlux.every(x=>x===0));
 const sameEpoch=['initialEnergy','origin','links','viscosity'].every(k=>JSON.stringify(before[k])===JSON.stringify(after[k]))&&['structure','thermal'].every(k=>JSON.stringify(before[k].config)===JSON.stringify(after[k].config))&&Object.keys(before.fluid.config).filter(k=>k!=='viscosity').every(k=>JSON.stringify(before.fluid.config[k])===JSON.stringify(after.fluid.config[k]));
 const checks={sameEpoch,endpointAudits:a.pass&&b.pass,closed:closed&&external.every(x=>Math.abs(x)<=energyTolerance),mass:massDelta.every(x=>x===0),energy:Math.abs(residual)<=energyTolerance,momentum:norm(momentumDelta)<=momentumTolerance,chronology:after.fluid.state.time>=before.fluid.state.time&&fracture>=0};
 return {pass:Object.values(checks).every(Boolean),checks,massDelta,momentumDelta,energyDelta,residual,external,fracture};
}
/** Inventory replay via the existing port, then independent BigInt per-revision totals. */
export function auditInventory(snapshot){
 const w=HydrosTransformation.restore(snapshot),r=w.report();
 const totals=items=>{const m=new Map();for(const i of items)for(const p of i.parts){const k=`${p.ref.id}@${p.ref.revision}`;m.set(k,(m.get(k)??0n)+BigInt(p.massG))}return [...m].sort(([a],[b])=>a<b?-1:a>b?1:0).map(([key,v])=>({key,value:v.toString()}))};
 const initial=totals(snapshot.initial.items),current=totals(snapshot.state.items),start=sumBig(snapshot.initial.owners.map(o=>BigInt(o.energyUJ))),remaining=sumBig(r.owners.map(o=>BigInt(o.energyUJ))),spent=sumBig(r.owners.map(o=>BigInt(o.spentUJ)));
 const checks={mass:JSON.stringify(initial)===JSON.stringify(current),budget:start===remaining+spent};
 return {version:1,pass:Object.values(checks).every(Boolean),checks,initial,current,budget:{initialUJ:start.toString(),remainingUJ:remaining.toString(),spentUJ:spent.toString(),residualUJ:(start-remaining-spent).toString()},operations:r.operations};
}
const sumBig=a=>a.reduce((s,x)=>s+x,0n);
/** Independent exact legacy stock accounting, distinct from TRANSFORMATION. */
export function auditMatter(terrain,snapshot){
 HydrosMatter.restore(terrain,snapshot);
 const initial=[0n,0n,0n,0n],remaining=initial.slice(),spent=initial.slice();let initialJ=0n,remainingJ=0n,spentJ=0n,experiments=0n;
 for(const c of snapshot){for(let i=0;i<4;i++){initial[i]+=BigInt(c.initialG[i]);remaining[i]+=BigInt(c.stockG[i]);spent[i]+=BigInt(c.spentG[i])}initialJ+=BigInt(c.heatInitialJ);remainingJ+=BigInt(c.heatRemainingJ);spentJ+=BigInt(c.heatSpentJ);experiments+=BigInt(c.specimens)}
 const checks={mass:initial.every((v,i)=>v===remaining[i]+spent[i]),heat:initialJ===remainingJ+spentJ,specimens:sumBig(spent)===120n*experiments&&spentJ===60n*experiments};
 return {version:1,pass:Object.values(checks).every(Boolean),checks,initialG:initial.map(String),remainingG:remaining.map(String),spentG:spent.map(String),heatJ:{initial:String(initialJ),remaining:String(remainingJ),spent:String(spentJ)},experiments:String(experiments)};
}
/** Reference-direction linear elasticity, recomputed without force evaluator. */
export function auditMechanics(snapshot,{energyTolerance=1e-4}={}){
 require(Number.isFinite(energyTolerance)&&energyTolerance>=0,'tolerance');const r=HydrosMechanics.restore(snapshot).report(),{config:c,state:s}=snapshot;
 const kinetic=sum(c.nodes.map((n,i)=>.5*n.mass*dot(s.v[i],s.v[i]))),elastic=sum(c.bars.map(b=>{const d=sub(c.nodes[b.b].position,c.nodes[b.a].position),L=norm(d),extension=dot(sub(s.u[b.b],s.u[b.a]),d)/L;return b.young*b.area*extension**2/(2*L)})),residual=kinetic+elastic-s.initialEnergy-s.externalWork+s.dissipation;
 const discrepancy=Math.max(Math.abs(kinetic-r.energy.kinetic),Math.abs(elastic-r.energy.elastic));const checks={observables:discrepancy<=1e-10*Math.max(1,kinetic,elastic),energy:Math.abs(residual)<=energyTolerance};
 return {version:1,pass:Object.values(checks).every(Boolean),checks,kinetic,elastic,residual,reportedResidual:r.energy.residual,energyTolerance};
}
