import {HydrosVelocityMoments as Moments} from './dispersio.js';
import {HydrosResidualPopulation,createResidualBasisPool,stepResidualTransport} from './fluids-residuum.js';
import {binary64Ticks,residualQuotient,residualGcd,prepareResidualRatio,applyResidualRatio,compactResidualRequest,expandResidualRequest,residualDyadicGradient,applyResidualDyadicRatio} from './residuum.js';
import {createMomentFluxPlan} from './fluids-fluxus.js';
const fail=m=>{throw new RangeError('HYDROS FLUIDS AEQUILIBRIUM: '+m);};
const positive=x=>typeof x==='number'&&Number.isFinite(x)&&x>0;
const valid=m=>m===null||m instanceof Moments;
const tickScaleSquared=1n<<2148n;
// Exact relative density gradient and transfer coefficient for represented inputs.
// Reduce static ratios once, keeping the per-step operands compact.
function compileExactEdge(a,b,g,volumes,slope){
 const va=volumes[a],vb=volumes[b],common=residualGcd(va,vb),left=vb/common,right=va/common;
 const num=slope*binary64Ticks(g),den=va*left*tickScaleSquared,d=residualGcd(num,den);
 return {left,right,num:num/d,den:den/d};
}
/** Overdamped pressure relaxation on caller-supplied fixed control volumes.
 * p=slope*mass/volume, g=mobility*area/distance, mass rate=g*(pA-pB).
 * Not the incompressible MAC pressure solver, not inertial fluid dynamics.
 */
export class HydrosPressureRelaxation {
 #volumes;#states;#slope;#edges;#incident;#p;#active;#activeOrder;#local;#maxStep;#residual;#pool;#exact;#capNumerator;#capDenominator;#adaptive;#carry;#duration;#ratios;#pending;#compactStorage;#nonCrossing;#requestBudget;
 constructor({volumesM3,states,interfaces,pressureSlopePaM3PerKg,localReduction=true,residualTransport=false,compactResidualBases=false,exactResidualGradients=false,adaptiveResidualArithmetic=exactResidualGradients,residualCarry=false,compactResidualStorage=false,residualCarryNonCrossing=false,maxResidualRequestTicks=null}={}){
  const n=volumesM3?.length;
  if(!Number.isSafeInteger(n)||n<1||n>1e6||!Array.from(volumesM3).every(positive)||!Array.isArray(states)||states.length!==n||!Array.from(states).every(valid)||!Array.isArray(interfaces)||!positive(pressureSlopePaM3PerKg)||typeof localReduction!=='boolean'||typeof residualTransport!=='boolean'||typeof compactResidualBases!=='boolean'||compactResidualBases&&!residualTransport||typeof exactResidualGradients!=='boolean'||exactResidualGradients&&!residualTransport||typeof adaptiveResidualArithmetic!=='boolean'||adaptiveResidualArithmetic&&!exactResidualGradients||typeof residualCarry!=='boolean'||residualCarry&&!adaptiveResidualArithmetic||typeof compactResidualStorage!=='boolean'||compactResidualStorage&&!residualTransport||typeof residualCarryNonCrossing!=='boolean'||residualCarryNonCrossing&&!residualCarry||maxResidualRequestTicks!==null&&(!residualCarry||typeof maxResidualRequestTicks!=='bigint'||maxResidualRequestTicks<1n))fail('configuration');
  this.#volumes=Float64Array.from(volumesM3);this.#residual=residualTransport;this.#exact=exactResidualGradients;this.#adaptive=adaptiveResidualArithmetic;this.#carry=residualCarry;this.#compactStorage=compactResidualStorage;this.#nonCrossing=residualCarryNonCrossing;this.#requestBudget=maxResidualRequestTicks;this.#pending=residualCarry?new Map():null;this.#pool=compactResidualBases?createResidualBasisPool():undefined;this.#states=states.map(m=>this.#wrap(m));this.#slope=pressureSlopePaM3PerKg;this.#local=localReduction;
  this.#p=Float64Array.from(this.#states,(m,i)=>this.#pressure(i,m));
  const map=new Map(),index=i=>Number.isSafeInteger(i)&&i>=0&&i<n;
  for(const f of interfaces){
   if(!f||!index(f.a)||!index(f.b)||f.a===f.b||!positive(f.areaM2)||!positive(f.distanceM)||!positive(f.mobilityKgPerMPaS))fail('interface');
   const mult=f.multiplicity??1;if(!Number.isSafeInteger(mult)||mult<1)fail('multiplicity');
   const a=Math.min(f.a,f.b),b=Math.max(f.a,f.b),key=a+':'+b,g=f.mobilityKgPerMPaS*(f.areaM2/f.distanceM)*mult;
   const total=(map.get(key)?.g??0)+g;if(!positive(g)||!positive(total))fail('conductance');
   map.set(key,{a,b,g:total});
  }
  this.#edges=Array.from(map.values());
  this.#incident=Array.from({length:n},()=>[]);this.#active=new Set();
  const sum=new Float64Array(n);
  const volumeTicks=this.#exact?Array.from(this.#volumes,binary64Ticks):null,slopeTicks=this.#exact?binary64Ticks(this.#slope):null;
  const sumTicks=this.#exact?Array(n).fill(0n):null;
  if(this.#exact){const shared=new Map();for(const e of this.#edges){
   const key=this.#adaptive?`${this.#volumes[e.a]}:${this.#volumes[e.b]}:${e.g}`:null;
   e.exact=key===null?undefined:shared.get(key);
   if(!e.exact){e.exact=compileExactEdge(e.a,e.b,e.g,volumeTicks,slopeTicks);if(key!==null)shared.set(key,e.exact);}
   const g=binary64Ticks(e.g);sumTicks[e.a]+=g;sumTicks[e.b]+=g;
  }}
  this.#edges.forEach(({a,b,g},k)=>{this.#incident[a].push(k);this.#incident[b].push(k);sum[a]+=g;sum[b]+=g;if(this.#local&&this.#different(k))this.#active.add(k);});
  let cap=Infinity;
  for(let i=0;i<n;i++)if(sum[i]>0){const r=this.#slope*sum[i]/this.#volumes[i];if(!positive(r)||!positive(1/r))fail('stability rate');cap=Math.min(cap,1/r);}
  this.#maxStep=cap;
  if(this.#exact)for(let i=0;i<n;i++)if(sumTicks[i]>0n){
   const num=volumeTicks[i]*tickScaleSquared,den=slopeTicks*sumTicks[i];
   if(this.#capNumerator===undefined||num*this.#capDenominator<this.#capNumerator*den){const d=residualGcd(num,den);this.#capNumerator=num/d;this.#capDenominator=den/d;}
  }
 }
 #wrap(m){return this.#residual&&m!==null?HydrosResidualPopulation.fromMoments(m,this.#pool,this.#compactStorage):m;}
 #pressure(i,m){const p=this.#slope*((m?.massKg??0)/this.#volumes[i]);if(!Number.isFinite(p)||(m!==null&&p<=0))fail('pressure range');return p;}
 #index(i){if(!Number.isSafeInteger(i)||i<0||i>=this.#states.length)fail('cell index');}
 #gradient({a,b,exact}){const x=this.#states[a]?.massTicks??0n,y=this.#states[b]?.massTicks??0n;return (exact.left===1n?x:x*exact.left)-(exact.right===1n?y:y*exact.right);}
 #compactGradient({a,b,exact}){const zero={mantissa:0n,exponent:0n};return residualDyadicGradient(this.#states[a]?.massDyadic()??zero,this.#states[b]?.massDyadic()??zero,exact.left,exact.right);}
 #ratio(k,dtTicks){const edge=this.#edges[k].exact;let ratio=this.#ratios.get(edge);if(!ratio){const prepared=prepareResidualRatio(edge.num*dtTicks,edge.den);
  // The pending ledger retains the original fixed denominator. Its conversion
  // factor is invariant for this edge descriptor and duration, not per face.
  ratio=this.#carry?{...prepared,carryScale:edge.den/prepared.denominator}:prepared;this.#ratios.set(edge,ratio);}return ratio;}
 // Equal-volume projection inequality is a certified filter: nearest-even
 // projection is monotone. Equality is never taken as proof of equilibrium.
 #differentExact(e){if(this.#adaptive&&e.exact.left===1n&&e.exact.right===1n&&(this.#states[e.a]?.massKg??0)!==(this.#states[e.b]?.massKg??0))return true;if(this.#compactStorage){if(e.exact.left===1n&&e.exact.right===1n){const a=this.#states[e.a],b=this.#states[e.b];return a===null?b!==null:b===null||!a.massEquals(b);}return this.#compactGradient(e).mantissa!==0n;}return this.#gradient(e)!==0n;}
 /** Detached signed unapplied transfer fractions, in mass ticks per edge.
  * An external replacement invalidates pending requests on its incident edges. */
 #pendingDecode(n){return this.#compactStorage?expandResidualRequest(n):n;}
 residualRequests(){return Array.from(this.#pending??[],([k,n])=>{const {a,b,exact}=this.#edges[k];return {a,b,numerator:this.#pendingDecode(n),denominator:exact.den};});}
 #different(k){const e=this.#edges[k];return this.#exact?this.#differentExact(e):this.#p[e.a]!==this.#p[e.b];}
 #refresh(edges){if(!this.#local)return;for(const k of edges){const active=this.#different(k),was=this.#active.has(k);if(active===was)continue;if(active)this.#active.add(k);else this.#active.delete(k);this.#activeOrder=undefined;}}
 // Cache the deterministic active order until membership changes. When the
 // frontier is dense, the existing ordered edge list already is that order.
 #indices(){if(!this.#local||this.#active.size===this.#edges.length)return this.#edges.keys();return this.#activeOrder??=(Array.from(this.#active).sort((a,b)=>a-b));}
 inspect(){return {cells:this.#states.length,interfaces:this.#edges.length,activeInterfaces:this.#local?this.#active.size:null,maxStepS:this.#maxStep,localReduction:this.#local,residualTransport:this.#residual,compactResidualBases:!!this.#pool,...(this.#exact?{exactResidualGradients:true,adaptiveResidualArithmetic:this.#adaptive,residualCarry:this.#carry}:{}),...(this.#compactStorage?{compactResidualStorage:true}:{}),...(this.#nonCrossing?{residualCarryNonCrossing:true}:{}),...(this.#requestBudget!==null?{maxResidualRequestTicks:this.#requestBudget}:{}),internedBases:this.#pool?.size()??0};}
 sampleCell(i){this.#index(i);return {moments:this.#states[i],pressurePa:this.#p[i],volumeM3:this.#volumes[i]};}
 snapshot(){return this.#states.slice();}
 /** Explicit externally authorized replacement, not a closed-system transfer. */
 setCell(i,m){this.#index(i);if(!valid(m))fail('cell moments');m=this.#wrap(m);const p=this.#pressure(i,m);this.#states[i]=m;this.#p[i]=p;if(this.#carry)for(const k of this.#incident[i])this.#pending.delete(k);this.#refresh(this.#incident[i]);}
 #plannedStep(faces,read,dt){const plan=createMomentFluxPlan(this.#states.length,faces);return (this.#residual?plan.stepResidualSparse:plan.stepSparse)(read,dt);}
 step(dt){
  if(!positive(dt)||dt>this.#maxStep)fail('explicit stability bound');
  const dtTicks=this.#exact?binary64Ticks(dt):null;
  if(this.#exact&&this.#capNumerator!==undefined&&dtTicks*this.#capDenominator>this.#capNumerator)fail('exact explicit stability bound');
  if(this.#adaptive&&this.#duration!==dt){this.#duration=dt;this.#ratios=new Map();}
  const pending=this.#carry?new Map():null,carryCandidates=this.#carry?[]:null;
  let float64Quotients=0,dyadicQuotients=0,integerQuotients=0,carriedTicks=0n;
  const indices=this.#indices(),faces=[];
  let examined=0,subTickInterfaces=0,inexactQuotients=0;
  for(const k of indices){examined++;const edge=this.#edges[k],{a,b,g}=edge;
   if(this.#exact){
    const compact=this.#compactStorage&&this.#adaptive?this.#compactGradient(edge):null;
    const d=compact?compact.mantissa:this.#gradient(edge);if(d===0n)continue;
    const {num,den}=edge.exact,sign=d>0n?1n:-1n,mag=d*sign;
    const ratio=this.#adaptive?this.#ratio(k,dtTicks):null;
    const result=compact?applyResidualDyadicRatio({mantissa:mag,exponent:compact.exponent},ratio):ratio?applyResidualRatio(mag,ratio):residualQuotient(mag*num*dtTicks,den);
    const {quotient,remainder}=result;
    if(result.path==='float64')float64Quotients++;else if(result.path==='dyadic')dyadicQuotients++;else integerQuotients++;
    if(remainder!==0n)inexactQuotients++;
    const from=d>0n?a:b,to=d>0n?b:a,f={from,to,massTicks:quotient};
    if(this.#carry&&(remainder!==0n||this.#pending.has(k))){
     // Store a signed request in the fixed denominator of this edge, so a
     // change of dt or direction never discards a fractional tick.
     const previous=this.#pendingDecode(this.#pending.get(k)??0n);
     const n=remainder===0n?previous:previous+sign*remainder*ratio.carryScale;
     pending.set(k,n);if(n*sign>=den)carryCandidates.push({k,sign,den,f});
    }
    if(quotient===0n)subTickInterfaces++;
    if(quotient!==0n||this.#carry&&carryCandidates.at(-1)?.f===f)faces.push(f);continue;
   }
   const d=this.#p[a]-this.#p[b];if(d===0)continue;
   const rate=g*Math.abs(d);if(!positive(rate))fail('mass rate range');
   faces.push({from:d>0?a:b,to:d>0?b:a,rateKgPerS:rate});
  }
  if(carryCandidates?.length){
   const outgoing=new Map(),net=this.#nonCrossing?new Map():null;
   const change=(i,q)=>{if(net)net.set(i,(net.get(i)??0n)+q);};
   for(const f of faces){outgoing.set(f.from,(outgoing.get(f.from)??0n)+f.massTicks);change(f.from,-f.massTicks);change(f.to,f.massTicks);}
   // Base requests have priority. Extra accumulated requests can consume only
   // the donor's remaining initial stock, never same-step incoming credits.
   for(const {k,sign,den,f} of carryCandidates){
    const n=pending.get(k),want=n*sign/den;
    if(want<=0n)continue;
    const left=(this.#states[f.from]?.massTicks??0n)-outgoing.get(f.from);
    let q=want<left?want:left;
    if(net&&q>0n){
     // Evaluate after all base transfers and earlier extras. An extra may
     // reduce, but never reverse, this edge's tentative density difference.
     const {a,b,exact}=this.#edges[k],x=(this.#states[a]?.massTicks??0n)+(net.get(a)??0n),y=(this.#states[b]?.massTicks??0n)+(net.get(b)??0n);
     const d=sign*(x*exact.left-y*exact.right),room=d>0n?d/(exact.left+exact.right):0n;
     if(q>room)q=room;
    }
    if(q>0n){change(f.from,-q);change(f.to,q);f.massTicks+=q;outgoing.set(f.from,outgoing.get(f.from)+q);pending.set(k,n-sign*q*den);carriedTicks+=q;}
   }
   let count=0;for(const f of faces)if(f.massTicks!==0n)faces[count++]=f;faces.length=count;
  }
  const precision=this.#exact?{subTickInterfaces,inexactQuotients,...(this.#adaptive?{float64Quotients,dyadicQuotients,integerQuotients}:{}),...(this.#carry?{carriedTicks}: {})}:{};
  // Validate and encode before touching the physical state. A budget is an
  // explicit refusal, not clipping, cancellation or creation of mass.
  if(pending)for(const [k,n] of pending){
   if(this.#requestBudget!==null&&(n<0n?-n:n)>this.#requestBudget*this.#edges[k].exact.den)fail('deferred request budget');
   if(this.#compactStorage)pending.set(k,compactResidualRequest(n));
  }
  const commitPending=()=>{if(pending)for(const [k,n] of pending){if(n===0n)this.#pending.delete(k);else this.#pending.set(k,n);}};
  if(faces.length===0){commitPending();return {examinedInterfaces:examined,recheckedInterfaces:0,groupedTransfers:0,affectedCells:0,...precision};}
  const read=i=>this.#states[i];
  const {updates,work}=this.#exact?stepResidualTransport(faces,read,dt):this.#plannedStep(faces,read,dt),pressures=new Map(),affected=new Set();
  for(const [i,m] of updates){pressures.set(i,this.#pressure(i,m));if(this.#local)for(const k of this.#incident[i])affected.add(k);}
  // Commit only after every transfer and new pressure has been validated.
  for(const [i,m] of updates){this.#states[i]=m;this.#p[i]=pressures.get(i);}
  commitPending();this.#refresh(affected);
  return {...work,examinedInterfaces:examined,recheckedInterfaces:affected.size,...precision};
 }
}
