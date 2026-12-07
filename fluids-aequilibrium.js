import {HydrosVelocityMoments as Moments} from './dispersio.js';
import {HydrosResidualPopulation,createResidualBasisPool} from './fluids-residuum.js';
import {createMomentFluxPlan} from './fluids-fluxus.js';
const fail=m=>{throw new RangeError('HYDROS FLUIDS AEQUILIBRIUM: '+m);};
const positive=x=>typeof x==='number'&&Number.isFinite(x)&&x>0;
const valid=m=>m===null||m instanceof Moments;
/** Overdamped pressure relaxation on caller-supplied fixed control volumes.
 * p=slope*mass/volume, g=mobility*area/distance, mass rate=g*(pA-pB).
 * Not the incompressible MAC pressure solver, not inertial fluid dynamics.
 */
export class HydrosPressureRelaxation {
 #volumes;#states;#slope;#edges;#incident;#p;#active;#local;#maxStep;#residual;#pool;
 constructor({volumesM3,states,interfaces,pressureSlopePaM3PerKg,localReduction=true,residualTransport=false,compactResidualBases=false}={}){
  const n=volumesM3?.length;
  if(!Number.isSafeInteger(n)||n<1||n>1e6||!Array.from(volumesM3).every(positive)||!Array.isArray(states)||states.length!==n||!Array.from(states).every(valid)||!Array.isArray(interfaces)||!positive(pressureSlopePaM3PerKg)||typeof localReduction!=='boolean'||typeof residualTransport!=='boolean'||typeof compactResidualBases!=='boolean'||compactResidualBases&&!residualTransport)fail('configuration');
  this.#volumes=Float64Array.from(volumesM3);this.#residual=residualTransport;this.#pool=compactResidualBases?createResidualBasisPool():undefined;this.#states=states.map(m=>this.#wrap(m));this.#slope=pressureSlopePaM3PerKg;this.#local=localReduction;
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
  this.#edges.forEach(({a,b,g},k)=>{this.#incident[a].push(k);this.#incident[b].push(k);sum[a]+=g;sum[b]+=g;if(this.#local&&this.#p[a]!==this.#p[b])this.#active.add(k);});
  let cap=Infinity;
  for(let i=0;i<n;i++)if(sum[i]>0){const r=this.#slope*sum[i]/this.#volumes[i];if(!positive(r)||!positive(1/r))fail('stability rate');cap=Math.min(cap,1/r);}
  this.#maxStep=cap;
 }
 #wrap(m){return this.#residual&&m!==null?HydrosResidualPopulation.fromMoments(m,this.#pool):m;}
 #pressure(i,m){const p=this.#slope*((m?.massKg??0)/this.#volumes[i]);if(!Number.isFinite(p)||(m!==null&&p<=0))fail('pressure range');return p;}
 #index(i){if(!Number.isSafeInteger(i)||i<0||i>=this.#states.length)fail('cell index');}
 #refresh(edges){if(!this.#local)return;for(const k of edges){const {a,b}=this.#edges[k];if(this.#p[a]===this.#p[b])this.#active.delete(k);else this.#active.add(k);}}
 inspect(){return {cells:this.#states.length,interfaces:this.#edges.length,activeInterfaces:this.#local?this.#active.size:null,maxStepS:this.#maxStep,localReduction:this.#local,residualTransport:this.#residual,compactResidualBases:!!this.#pool,internedBases:this.#pool?.size()??0};}
 sampleCell(i){this.#index(i);return {moments:this.#states[i],pressurePa:this.#p[i],volumeM3:this.#volumes[i]};}
 snapshot(){return this.#states.slice();}
 /** Explicit externally authorized replacement, not a closed-system transfer. */
 setCell(i,m){this.#index(i);if(!valid(m))fail('cell moments');m=this.#wrap(m);const p=this.#pressure(i,m);this.#states[i]=m;this.#p[i]=p;this.#refresh(this.#incident[i]);}
 step(dt){
  if(!positive(dt)||dt>this.#maxStep)fail('explicit stability bound');
  const indices=this.#local?Array.from(this.#active).sort((a,b)=>a-b):this.#edges.keys(),faces=[];
  let examined=0;
  for(const k of indices){examined++;const {a,b,g}=this.#edges[k],d=this.#p[a]-this.#p[b];if(d===0)continue;
   const rate=g*Math.abs(d);if(!positive(rate))fail('mass rate range');
   faces.push({from:d>0?a:b,to:d>0?b:a,rateKgPerS:rate});
  }
  if(faces.length===0)return {examinedInterfaces:examined,recheckedInterfaces:0,groupedTransfers:0,affectedCells:0};
  const plan=createMomentFluxPlan(this.#states.length,faces),{updates,work}=(this.#residual?plan.stepResidualSparse:plan.stepSparse)(i=>this.#states[i],dt),pressures=new Map(),affected=new Set();
  for(const [i,m] of updates){pressures.set(i,this.#pressure(i,m));if(this.#local)for(const k of this.#incident[i])affected.add(k);}
  // Commit only after every transfer and new pressure has been validated.
  for(const [i,m] of updates){this.#states[i]=m;this.#p[i]=pressures.get(i);}
  this.#refresh(affected);
  return {...work,examinedInterfaces:examined,recheckedInterfaces:affected.size};
 }
}
