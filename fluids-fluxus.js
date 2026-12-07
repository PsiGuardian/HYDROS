import {stepResidualTransport} from './fluids-residuum.js';
import {HydrosVelocityMoments as Moments} from './dispersio.js';
const fail=m=>{throw new RangeError('HYDROS FLUXUS: '+m);};
const positive=x=>typeof x==='number'&&Number.isFinite(x)&&x>0;
/** Compile externally prescribed directed mass rates (kg/s).
 * Repeated equivalent subfaces between the same ordered pair are grouped.
 * The caller owns geometry, pressure, flux closure and the physical clock.
 */
export function createMomentFluxPlan(cellCount,faces){
 if(!Number.isSafeInteger(cellCount)||cellCount<1||cellCount>1e6||!Array.isArray(faces))fail('plan shape');
 const pairs=new Map();let representedFaces=0;
 const index=i=>Number.isSafeInteger(i)&&i>=0&&i<cellCount;
 for(const f of faces){
  if(!f||!index(f.from)||!index(f.to)||f.from===f.to||!positive(f.rateKgPerS))fail('face');
  const multiplicity=f.multiplicity===undefined?1:f.multiplicity;
  if(!Number.isSafeInteger(multiplicity)||multiplicity<1)fail('multiplicity');
  representedFaces+=multiplicity;if(!Number.isSafeInteger(representedFaces))fail('face count overflow');
  const key=f.from+':'+f.to,rate=f.rateKgPerS*multiplicity,old=pairs.get(key);
  const total=(old?.rate??0)+rate;if(!positive(rate)||!positive(total))fail('rate overflow');
  pairs.set(key,{from:f.from,to:f.to,rate:total});
 }
 const edges=Array.from(pairs.values());
 const inspection=Object.freeze({cellCount,descriptors:faces.length,representedFaces,groupedInterfaces:edges.length});
 const api=Object.freeze({
  inspect(){return inspection;},
  stepResidualSparse(read,dt){return stepResidualTransport(edges,read,dt);},
  /** Sparse transaction. read(i) returns immutable initial cell moments.
   * Only affected indices are read or returned; caller owns untouched cells.
   */
  stepSparse(read,dt){
   if(typeof read!=='function'||!positive(dt))fail('step shape or duration');
   const initial=new Map(),get=i=>{
    if(!initial.has(i)){const m=read(i);if(m!==null&&!(m instanceof Moments))fail('cell moments');initial.set(i,m);}
    return initial.get(i);
   };
   const outgoing=new Map(),flows=[];
   for(const e of edges){
    const mass=e.rate*dt,donor=get(e.from);
    if(!positive(mass)||donor===null)fail('unrepresentable flux or empty donor');
    const total=(outgoing.get(e.from)??0)+mass;
    if(!Number.isFinite(total)||total>donor.massKg)fail('outgoing mass exceeds donor');
    outgoing.set(e.from,total);flows.push({from:e.from,to:e.to,mass});
   }
   const next=new Map();
   for(const [i,m] of outgoing){
    const donor=get(i),remaining=donor.massKg-m;
    if(remaining===donor.massKg)fail('unrepresentable debit');
    next.set(i,remaining===0?null:donor.massPortion(remaining));
   }
   for(const f of flows){
    const portion=get(f.from).massPortion(f.mass),receiver=next.has(f.to)?next.get(f.to):get(f.to);
    if(receiver===null)next.set(f.to,portion);
    else {
     const combined=receiver.merge(portion);
     if(combined.massKg<=receiver.massKg||combined.massKg<=portion.massKg)fail('unrepresentable credit');
     next.set(f.to,combined.massPortion(combined.massKg));
    }
   }
   return {updates:next,work:{groupedTransfers:flows.length,affectedCells:next.size}};
  },
  step(states,dt){
   if(!Array.isArray(states)||states.length!==cellCount||!positive(dt))fail('step shape or duration');
   for(let i=0;i<cellCount;i++)if(states[i]!==null&&!(states[i] instanceof Moments))fail('cell moments');
   const {updates,work}=api.stepSparse(i=>states[i],dt),next=states.slice();
   for(const [i,m] of updates)next[i]=m;
   return {states:next,work};
  }
 });
 return api;
}
