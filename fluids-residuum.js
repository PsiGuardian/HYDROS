import {binary64Ticks,ticksBinary64} from './residuum.js';
import {HydrosVelocityMoments as Moments} from './dispersio.js';
const fail=m=>{throw new RangeError('HYDROS FLUIDS RESIDUUM: '+m);};
const token=Symbol('residual population');
/** Reference transport: exact dyadic mass per immutable initial distribution.
 * Conserves each distribution's weight, hence all its linear extensive moments.
 * Quantized proportional partition; never subtract rounded raw moments.
 * Intentionally opt-in: support can grow with the number of source populations.
 */
export class HydrosResidualPopulation {
 #parts;#total;
 constructor(key,parts){if(key!==token||!parts.size)fail('population');this.#parts=parts;this.#total=0n;for(const q of parts.values())this.#total+=q;if(this.#total<=0n)fail('mass');ticksBinary64(this.#total);}
 static fromMoments(m){if(!(m instanceof Moments))fail('moments');return new HydrosResidualPopulation(token,new Map([[Object.freeze({moments:m}),binary64Ticks(m.massKg)]]));}
 get massTicks(){return this.#total;}
 get massKg(){return ticksBinary64(this.#total);}
 get basisCount(){return this.#parts.size;}
 /** Read-only basis identities and exact weights, for independent closed audits. */
 weights(){return new Map(this.#parts);}
 split(q){
  if(typeof q!=='bigint'||q<=0n||q>this.#total)fail('split mass');
  if(q===this.#total)return [null,this];
  const left=new Map(),right=new Map();let prefix=0n,allocated=0n;
  for(const [basis,m] of this.#parts){prefix+=m;const next=prefix*q/this.#total,d=next-allocated;allocated=next;if(d)right.set(basis,d);if(m>d)left.set(basis,m-d);}
  return [new HydrosResidualPopulation(token,left),new HydrosResidualPopulation(token,right)];
 }
 merge(other){if(!(other instanceof HydrosResidualPopulation))fail('population');const parts=new Map(this.#parts);for(const [b,q] of other.#parts)parts.set(b,(parts.get(b)??0n)+q);return new HydrosResidualPopulation(token,parts);}
 /** Rounded observation only. Do not feed this back into authoritative state. */
 report(){let m=null;for(const [basis,q] of this.#parts){const p=basis.moments.massPortion(ticksBinary64(q));m=m===null?p:m.merge(p);}return {...m.report(),exactMassTicks:this.#total.toString(),basisCount:this.#parts.size,massProjectionKg:this.massKg,massProjectionResidualTicks:(this.#total-binary64Ticks(this.massKg)).toString()};}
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
