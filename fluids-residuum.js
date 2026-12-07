import {binary64Ticks,ticksBinary64} from './residuum.js';
import {HydrosVelocityMoments as Moments} from './dispersio.js';
const fail=m=>{throw new RangeError('HYDROS FLUIDS RESIDUUM: '+m);};
const token=Symbol('residual population'),pools=new WeakSet();
const gcd=(a,b)=>{if(a<0n)a=-a;while(b){const r=a%b;a=b;b=r;}return a;};
/** Exact equality of represented mean and specific central tensor, not a
 * claim of equality of microscopic distributions or higher moments. */
export function residualShapeKey(m){
 if(!(m instanceof Moments))fail('moments');
 const r=m.report(),mass=binary64Ticks(r.massKg);
 const tensor=r.dispersionKgM2ps2.map(x=>{const q=binary64Ticks(x);if(q===0n)return '0';const d=gcd(q,mass);return `${q/d}/${mass/d}`;});
 return JSON.stringify([r.meanVelocityMps.map(x=>Object.is(x,-0)?'-0':String(x)),tensor]);
}
/** Scoped bounded interning. Once full, new shapes remain independent. */
export function createResidualBasisPool(limit=4096){
 if(!Number.isSafeInteger(limit)||limit<1)fail('basis pool limit');
 const entries=new Map();
 const pool=Object.freeze({intern(m){const key=residualShapeKey(m);let b=entries.get(key);if(!b){b=Object.freeze({moments:m});if(entries.size<limit)entries.set(key,b);}return b;},size(){return entries.size;}});pools.add(pool);return pool;
}
/** Reference transport: exact dyadic mass per immutable initial distribution.
 * Conserves each distribution's weight, hence all its linear extensive moments.
 * Quantized proportional partition; never subtract rounded raw moments.
 * Intentionally opt-in: support can grow with the number of source populations.
 */
export class HydrosResidualPopulation {
 #parts;#basis;#total;#mass;
 constructor(key,parts,basis,total){
  if(key!==token)fail('population');
  if(parts===null){this.#basis=basis;this.#total=total;this.#parts=null;}
  else {if(!parts.size)fail('population');this.#total=0n;for(const q of parts.values())this.#total+=q;
   if(parts.size===1){this.#basis=parts.keys().next().value;this.#parts=null;}else this.#parts=parts;}
  if(this.#total<=0n)fail('mass');this.#mass=ticksBinary64(this.#total);
 }
 static #single(basis,q){return new HydrosResidualPopulation(token,null,basis,q);}
 static fromMoments(m,pool){if(!(m instanceof Moments)||pool!==undefined&&!pools.has(pool))fail('moments or basis pool');return this.#single(pool?pool.intern(m):Object.freeze({moments:m}),binary64Ticks(m.massKg));}
 get massTicks(){return this.#total;}
 get massKg(){return this.#mass;}
 get basisCount(){return this.#parts?.size??1;}
 /** Read-only basis identities and exact weights, for independent closed audits. */
 weights(){return this.#parts?new Map(this.#parts):new Map([[this.#basis,this.#total]]);}
 split(q){
  if(typeof q!=='bigint'||q<=0n||q>this.#total)fail('split mass');
  if(q===this.#total)return [null,this];
  if(this.#parts===null)return [HydrosResidualPopulation.#single(this.#basis,this.#total-q),HydrosResidualPopulation.#single(this.#basis,q)];
  const left=new Map(),right=new Map();let prefix=0n,allocated=0n;
  for(const [basis,m] of this.#parts){prefix+=m;const next=prefix*q/this.#total,d=next-allocated;allocated=next;if(d)right.set(basis,d);if(m>d)left.set(basis,m-d);}
  return [new HydrosResidualPopulation(token,left),new HydrosResidualPopulation(token,right)];
 }
 merge(other){
  if(!(other instanceof HydrosResidualPopulation))fail('population');
  if(this.#parts===null&&other.#parts===null&&this.#basis===other.#basis)return HydrosResidualPopulation.#single(this.#basis,this.#total+other.#total);
  const parts=this.weights();for(const [b,q] of other.#parts??[[other.#basis,other.#total]])parts.set(b,(parts.get(b)??0n)+q);return new HydrosResidualPopulation(token,parts);
 }
 /** Rounded observation only. Do not feed this back into authoritative state. */
 report(){let m=null;for(const [basis,q] of this.#parts??[[this.#basis,this.#total]]){const mass=ticksBinary64(q),p=mass<=basis.moments.massKg?basis.moments.massPortion(mass):basis.moments.rescaleMass(mass);m=m===null?p:m.merge(p);}return {...m.report(),exactMassTicks:this.#total.toString(),basisCount:this.basisCount,massProjectionKg:this.massKg,massProjectionResidualTicks:(this.#total-binary64Ticks(this.massKg)).toString()};}
}
/** FLUXUS compiled edges, exact paired transfers of rounded requested masses.
 * All outgoing transfers are funded before any credit; no same-step forwarding.
 * Per-donor sequential partition differs from ideal proportional splitting by
 * quantization; each prefix allocation is rounded down by less than one tick.
 */
export function stepResidualTransport(edges,read,dt){
 if(typeof read!=='function'||typeof dt!=='number'||!Number.isFinite(dt)||dt<=0)fail('step');
 const initial=new Map(),next=new Map(),flows=[];
 const get=i=>{if(!initial.has(i)){const m=read(i);if(m!==null&&!(m instanceof HydrosResidualPopulation))fail('cell');initial.set(i,m);}return initial.get(i);};
 for(const e of edges){const mass=e.rate*dt,q=binary64Ticks(mass);if(q<=0n)fail('unrepresentable flux product');const donor=next.has(e.from)?next.get(e.from):get(e.from);if(donor===null||q>donor.massTicks)fail('outgoing mass exceeds donor');const [left,portion]=donor.split(q);next.set(e.from,left);flows.push({to:e.to,portion});}
 for(const {to,portion} of flows){const r=next.has(to)?next.get(to):get(to);next.set(to,r===null?portion:r.merge(portion));}
 return {updates:next,work:{groupedTransfers:flows.length,affectedCells:next.size}};
}
