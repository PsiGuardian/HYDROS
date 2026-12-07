import {binary64Ticks,ticksBinary64,residualGcd,compactResidualTicks,expandResidualTicks,residualStorageDyadic,exactResidualFloatSum} from './residuum.js';
import {HydrosVelocityMoments as Moments} from './dispersio.js';
const fail=m=>{throw new RangeError('HYDROS FLUIDS RESIDUUM: '+m);};
const token=Symbol('residual population'),pools=new WeakSet();
/** Exact equality of represented mean and specific central tensor, not a
 * claim of equality of microscopic distributions or higher moments. */
export function residualShapeKey(m){
 if(!(m instanceof Moments))fail('moments');
 const r=m.report(),mass=binary64Ticks(r.massKg);
 const tensor=r.dispersionKgM2ps2.map(x=>{const q=binary64Ticks(x);if(q===0n)return '0';const d=residualGcd(q,mass);return `${q/d}/${mass/d}`;});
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
 #parts;#basis;#total;#mass;#compact;
 constructor(key,parts,basis,total,compact=false,exactFloat=false){
  if(key!==token)fail('population');
  this.#compact=compact;
  if(exactFloat){this.#basis=basis;this.#parts=null;this.#mass=total;this.#total=total;return;}
  if(parts===null){this.#basis=basis;this.#parts=null;}
  else {if(!parts.size)fail('population');
   // Internal callers constructing a complete partition know its exact total.
   // Encoded maps are freshly owned by this population and never exposed.
   if(parts.size===1){this.#basis=parts.keys().next().value;this.#parts=null;}
   else this.#parts=parts;}
  if(total<=0n)fail('mass');this.#mass=ticksBinary64(total);
  this.#total=compact?compactResidualTicks(total,this.#mass):total;
 }
 static #single(basis,q,compact){return new HydrosResidualPopulation(token,null,basis,q,compact);}
 static #singleFloat(basis,mass){return new HydrosResidualPopulation(token,null,basis,mass,true,true);}
 static fromMoments(m,pool,compact=false){if(!(m instanceof Moments)||pool!==undefined&&!pools.has(pool)||typeof compact!=='boolean')fail('moments or basis pool');const basis=pool?pool.intern(m):Object.freeze({moments:m});return compact?this.#singleFloat(basis,m.massKg):this.#single(basis,binary64Ticks(m.massKg),false);}
 #decode(q){return this.#compact?expandResidualTicks(q):q;}
 get massTicks(){return this.#decode(this.#total);}
 get massKg(){return this.#mass;}
 /** Detached transient operand; not a new authoritative mass. */
 massDyadic(){return residualStorageDyadic(this.#total);}
 massEquals(other){return other instanceof HydrosResidualPopulation&&(this.#compact===other.#compact?this.#total===other.#total:this.massTicks===other.massTicks);}
 get basisCount(){return this.#parts?.size??1;}
 /** Read-only basis identities and exact weights, for independent closed audits. */
 weights(){return this.#parts?(this.#compact?new Map(Array.from(this.#parts,([b,q])=>[b,this.#decode(q)])):new Map(this.#parts)):new Map([[this.#basis,this.massTicks]]);}
 /** Counts stored scalar representations, including cached multi-basis totals.
  * Integer bit lengths are logical payloads, not measured JS heap bytes. */
 storageReport(){let float64=0,integers=0,integerBits=0;const count=q=>{if(typeof q==='number')float64++;else{integers++;integerBits+=(q<0n?-q:q).toString(2).length;}};count(this.#total);if(this.#parts)for(const q of this.#parts.values())count(q);return {compact:this.#compact,float64,integers,integerBits};}
 split(q){
  const total=this.massTicks;
  if(typeof q!=='bigint'||q<=0n||q>total)fail('split mass');
  if(q===total)return [null,this];
  if(this.#parts===null){
   if(typeof this.#total==='number'&&(q<=9007199254740991n||(q&65535n)===0n)){
    const part=ticksBinary64(q);
    if(binary64Ticks(part)===q){const left=exactResidualFloatSum(this.#total,-part);if(left!==null&&left>0)return [HydrosResidualPopulation.#singleFloat(this.#basis,left),HydrosResidualPopulation.#singleFloat(this.#basis,part)];}
   }
   return [HydrosResidualPopulation.#single(this.#basis,total-q,this.#compact),HydrosResidualPopulation.#single(this.#basis,q,this.#compact)];
  }
  const left=new Map(),right=new Map();let prefix=0n,allocated=0n;
  for(const [basis,stored] of this.#parts){const m=this.#decode(stored);prefix+=m;const next=prefix===total?q:prefix*q/total,d=next-allocated;allocated=next;
   if(d)right.set(basis,this.#compact?(d===m?stored:compactResidualTicks(d)):d);
   if(m>d)left.set(basis,this.#compact?(d===0n?stored:compactResidualTicks(m-d)):m-d);
  }
  return [new HydrosResidualPopulation(token,left,undefined,total-q,this.#compact),new HydrosResidualPopulation(token,right,undefined,q,this.#compact)];
 }
 merge(other){
  if(!(other instanceof HydrosResidualPopulation))fail('population');
  if(this.#parts===null&&other.#parts===null&&this.#basis===other.#basis){
   if(typeof this.#total==='number'&&typeof other.#total==='number'){const mass=exactResidualFloatSum(this.#total,other.#total);if(mass!==null)return HydrosResidualPopulation.#singleFloat(this.#basis,mass);}
   return HydrosResidualPopulation.#single(this.#basis,this.massTicks+other.massTicks,this.#compact);
  }
  const parts=new Map(this.#parts??[[this.#basis,this.#total]]);
  for(const [b,stored] of other.#parts??[[other.#basis,other.#total]]){
   if(!parts.has(b)&&this.#compact===other.#compact){parts.set(b,stored);continue;}
   const old=parts.get(b);
   if(this.#compact&&typeof old==='number'&&typeof stored==='number'){
    const sum=exactResidualFloatSum(old,stored);if(sum!==null){parts.set(b,sum);continue;}
   }
   const value=(old===undefined?0n:this.#decode(old))+other.#decode(stored);
   parts.set(b,this.#compact?compactResidualTicks(value):value);
  }
  return new HydrosResidualPopulation(token,parts,undefined,this.massTicks+other.massTicks,this.#compact);
 }
 /** Rounded observation only. Do not feed this back into authoritative state. */
 report(){let m=null;for(const [basis,stored] of this.#parts??[[this.#basis,this.#total]]){const mass=ticksBinary64(this.#decode(stored)),p=mass<=basis.moments.massKg?basis.moments.massPortion(mass):basis.moments.rescaleMass(mass);m=m===null?p:m.merge(p);}return {...m.report(),exactMassTicks:this.massTicks.toString(),basisCount:this.basisCount,massProjectionKg:this.massKg,massProjectionResidualTicks:(this.massTicks-binary64Ticks(this.massKg)).toString()};}
}
/** FLUXUS compiled edges, exact paired transfers of rounded requested masses
 * or positive prequantized integer massTicks from the pressure closure.
 * All outgoing transfers are funded before any credit; no same-step forwarding.
 * Per-donor sequential partition differs from ideal proportional splitting by
 * quantization; each prefix allocation is rounded down by less than one tick.
 */
export function stepResidualTransport(edges,read,dt){
 if(typeof read!=='function'||typeof dt!=='number'||!Number.isFinite(dt)||dt<=0)fail('step');
 const initial=new Map(),next=new Map(),flows=[];
 const get=i=>{if(!initial.has(i)){const m=read(i);if(m!==null&&!(m instanceof HydrosResidualPopulation))fail('cell');initial.set(i,m);}return initial.get(i);};
 for(const e of edges){const q=e.massTicks===undefined?binary64Ticks(e.rate*dt):e.massTicks;if(typeof q!=='bigint'||q<=0n)fail('unrepresentable flux product');const donor=next.has(e.from)?next.get(e.from):get(e.from);if(donor===null||q>donor.massTicks)fail('outgoing mass exceeds donor');const [left,portion]=donor.split(q);next.set(e.from,left);flows.push({to:e.to,portion});}
 for(const {to,portion} of flows){const r=next.has(to)?next.get(to):get(to);next.set(to,r===null?portion:r.merge(portion));}
 return {updates:next,work:{groupedTransfers:flows.length,affectedCells:next.size}};
}
