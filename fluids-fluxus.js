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
 return Object.freeze({
  inspect(){return inspection;},
  /** Synchronous first-order donor mixing. Null means zero mass.
   * Each flux samples the initial donor distribution, not incoming material.
   * No pressure work, thermal conversion or evolution of individual positions.
   * Pure transaction: input array and moment objects are never mutated.
   */
  step(states,dt){
   if(!Array.isArray(states)||states.length!==cellCount||!positive(dt))fail('step shape or duration');
   for(let i=0;i<cellCount;i++)if(states[i]!==null&&!(states[i] instanceof Moments))fail('cell moments');
   const outgoing=new Map(),flows=[];
   for(const e of edges){
    const mass=e.rate*dt,donor=states[e.from];
    if(!positive(mass)||donor===null)fail('unrepresentable flux or empty donor');
    const total=(outgoing.get(e.from)??0)+mass;
    if(!Number.isFinite(total)||total>donor.massKg)fail('outgoing mass exceeds donor');
    outgoing.set(e.from,total);flows.push({from:e.from,to:e.to,mass});
   }
   const next=states.slice(),touched=new Set();
   for(const [i,m] of outgoing){
    const remaining=states[i].massKg-m;
    if(remaining===states[i].massKg)fail('unrepresentable debit');
    next[i]=remaining===0?null:states[i].massPortion(remaining);touched.add(i);
   }
   for(const f of flows){
    const portion=states[f.from].massPortion(f.mass),receiver=next[f.to];
    if(receiver===null)next[f.to]=portion;
    else {
     const combined=receiver.merge(portion);
     if(combined.massKg<=receiver.massKg||combined.massKg<=portion.massKg)fail('unrepresentable credit');
     next[f.to]=combined.massPortion(combined.massKg);
    }
    touched.add(f.to);
   }
   return {states:next,work:{groupedTransfers:flows.length,affectedCells:touched.size}};
  }
 });
}
