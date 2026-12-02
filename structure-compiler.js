import {HydrosStructure,STRUCTURE_LIMITS as L} from './structure.js';
import {compileAnalytic} from './structure-analytic.js';
import {partitionStructure,extractStructureIsland,ballisticHorizon,guardedBallistic} from './structure-multiscale.js';
export const COMPILER_PORT_VERSION=1;
const check=(x,m)=>{if(!x)throw new RangeError('HYDROS compiler: '+m)};
const clone=structuredClone;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const eq=(a,b)=>a.every((x,i)=>Object.is(x,b[i]));
function options(o={}){
 check(o&&typeof o==='object'&&!Array.isArray(o)&&Object.keys(o).every(k=>['horizon','window','maxWork','maxWindows','policy'].includes(k)),'options');
 const r={horizon:o.horizon??4,window:o.window??.25,maxWork:o.maxWork??L.work,maxWindows:o.maxWindows??4096,policy:o.policy??'auto'};
 check(['auto','numeric'].includes(r.policy),'policy');
 for(const k of ['horizon','window'])check(Number.isFinite(r[k])&&r[k]>=1e-9&&r[k]<=1e6,k);
 check(Number.isSafeInteger(r.maxWork)&&r.maxWork>=1&&r.maxWork<=L.work,'maxWork');check(Number.isSafeInteger(r.maxWindows)&&r.maxWindows>=1&&r.maxWindows<=16384,'maxWindows');return r;
}
function classify(s,h,policy){
 if(policy==='numeric')return {mode:'numeric',origin:s,until:s.state.time,reason:'explicit-numeric'};
 const w=HydrosStructure.restore(s),r=w.report();
 if(s.config.nodes.every((n,i)=>n.fixed||(s.state.v[i].every(x=>Object.is(x,0))&&r.forces[i].every(x=>x===0)&&s.state.x[i].every(x=>!Object.is(x,-0)))))return {mode:'invariant',origin:s,until:Infinity,reason:null};
 const horizon=Math.min(h,1e15-s.state.time);
 if(horizon>=1e-12&&s.state.time+horizon>s.state.time){
  const t=compileAnalytic(s,horizon);
  if(t.admissible)return {mode:'analytic',origin:s,until:s.state.time+t.horizon,trajectory:t,reason:null};
  const safe=ballisticHorizon(s)?.horizon??0;
  if(safe>0&&(s.config.contactPairs.length||s.config.planes.length))return {mode:'guarded',origin:s,until:s.state.time,reason:t.certificate.reason};
  return {mode:'numeric',origin:s,until:s.state.time,reason:t.certificate.reason};
 }
 return {mode:'numeric',origin:s,until:s.state.time,reason:'clock-resolution'};
}
// Evaluate one immutable segment. Constant-load work is measured from its own origin,
// not repeatedly accumulated at observation times. Other ledgers are unchanged.
function materialize(b,t){
 const s=clone(b.origin),z=s.state;check(t>=z.time,'time before segment');
 if(b.mode==='invariant'){z.time=t;return s}
 if(b.mode==='analytic'){
  check(t<=b.until,'expired trajectory');const dt=t-z.time;
  for(const p of b.trajectory.certificate.parts){const i=p.node,next=b.trajectory.sample(i,dt);z.externalWork+=dot(p.F,next.position.map((x,j)=>x-z.x[i][j]));z.x[i]=next.position;z.v[i]=next.velocity}z.time=t;return s;
 }
 check(t===z.time,'numeric branch not synchronized');return s;
}
/** Persistent mechanical plan. Graph and trajectory origins are reused across queries.
 * No implicit contact discovery, no approximate sleeping, no replacement of STRUCTURE v1. */
const FORK=Symbol("validated compiler fork");
export class HydrosCompiler {
 #base;#groups;#index;#branches;#time;#options;#slow;#until;#stats;#last;#journal=[];
 constructor(snapshot,opts={},token){
  if(token===FORK)return;
  this.#options=options(opts);this.#base=HydrosStructure.restore(snapshot).snapshot();this.#time=this.#base.state.time;
  const initial=[];this.#groups=partitionStructure(this.#base.config).map(g=>{const l=extractStructureIsland(this.#base,g);initial.push(l.snapshot);return {...g,cost:l.cost,initialFracture:l.initialFracture}});
  this.#index=new Map();this.#groups.forEach((g,k)=>g.nodes.forEach((n,i)=>this.#index.set(n,[k,i])));
  const cache=new Map();this.#branches=initial.map(s=>{const key=JSON.stringify(s,(_,v)=>Object.is(v,-0)?"-0":v);if(!cache.has(key))cache.set(key,classify(s,this.#options.horizon,this.#options.policy));return cache.get(key)});
  this.#stats={partitions:1,classifications:cache.size,sharedInitial:this.#groups.length-cache.size,advances:0,loadChanges:0,localSubsteps:0,guardedPrefixes:0,fastBarriers:0};this.#last={classifications:0,localSubsteps:0,guardedPrefixes:0,workUnits:0,windows:0,sharedReuses:0};this.#refresh();
 }
 /** Copy private mutable containers, share immutable plans and trajectory origins. */
 fork(){const w=new HydrosCompiler(null,{},FORK);w.#base=this.#base;w.#groups=this.#groups;w.#index=this.#index;w.#options=this.#options;w.#branches=this.#branches.slice();w.#time=this.#time;w.#slow=this.#slow;w.#until=this.#until;w.#stats={...this.#stats};w.#last={...this.#last};w.#journal=this.#journal.slice();return w}
 #refresh(){this.#slow=[];this.#until=Infinity;for(let i=0;i<this.#branches.length;i++){const b=this.#branches[i];if(b.mode==='numeric'||b.mode==='guarded')this.#slow.push(i);else this.#until=Math.min(this.#until,b.until)}}
 get time(){return this.#time}
 checkpoint(){return {schemaVersion:1,base:clone(this.#base),options:clone(this.#options),journal:clone(this.#journal)}}
 static restore(checkpoint){check(checkpoint&&Object.keys(checkpoint).length===4&&checkpoint.schemaVersion===1&&Array.isArray(checkpoint.journal)&&checkpoint.journal.length<=10000,'checkpoint');const c=new HydrosCompiler(checkpoint.base,checkpoint.options);for(const e of checkpoint.journal){check(Array.isArray(e),'journal entry');if(e[0]==='advance'&&e.length===2)c.advance(e[1]);else if(e[0]==='load'&&e.length===3)c.setLoad(e[1],e[2]);else throw new RangeError('HYDROS compiler: journal command')}return c}
 #reserve(){check(this.#journal.length<10000,'journal capacity; checkpoint/rebase explicitly')}

 #node(n){check(Number.isSafeInteger(n)&&this.#index.has(n),'node');return this.#index.get(n)}
 sample(node){const [k,i]=this.#node(node),b=this.#branches[k],z=b.origin.state;const q=b.mode==='analytic'?b.trajectory.sample(i,this.#time-z.time):{position:z.x[i].slice(),velocity:z.v[i].slice()};return {node,time:this.#time,mode:b.mode,...q}}
 // Return a physical STRUCTURE v1 snapshot; materialize every island exactly once.
 snapshot(){const s=clone(this.#base),z=s.state;z.time=this.#time;for(let k=0;k<this.#groups.length;k++){const g=this.#groups[k],b=materialize(this.#branches[k],this.#time).state;g.nodes.forEach((n,i)=>{z.x[n]=b.x[i];z.v[n]=b.v[i];z.loads[n]=b.loads[i]});g.bars.forEach((n,i)=>z.brokenAt[n]=b.brokenAt[i]);z.externalWork+=b.externalWork;z.dampingLoss+=b.dampingLoss;z.fractureLoss+=b.fractureLoss-g.initialFracture}return s}
 report(){return HydrosStructure.restore(this.snapshot()).report()}
 assert(){return HydrosStructure.restore(this.snapshot()).assert()}
 inspect(){return {schemaVersion:1,time:this.#time,options:clone(this.#options),nextAnalyticExpiry:Number.isFinite(this.#until)?this.#until:null,groups:this.#groups.map((g,i)=>({nodes:g.nodes.slice(),bars:g.bars.slice(),mode:this.#branches[i].mode,origin:this.#branches[i].origin.state.time,until:Number.isFinite(this.#branches[i].until)?this.#branches[i].until:null,reason:this.#branches[i].reason})),distinctBranches:new Set(this.#branches).size,totals:clone(this.#stats),last:clone(this.#last)}}
 setLoad(node,force){const [k,i]=this.#node(node);check(Array.isArray(force)&&force.length===3&&force.every(x=>Number.isFinite(x)&&Math.abs(x)<=1e15),'force');const b=this.#branches[k];if(eq(b.origin.state.loads[i],force))return {changed:false,time:this.#time};this.#reserve();const w=HydrosStructure.restore(materialize(b,this.#time));w.setLoad(i,force);const next=classify(w.snapshot(),this.#options.horizon,this.#options.policy);this.#branches[k]=next;this.#stats.loadChanges++;this.#stats.classifications++;this.#journal.push(["load",node,force.slice()]);this.#refresh();return {changed:true,time:this.#time,mode:next.mode}}
 advance(duration){
  check(Number.isFinite(duration)&&duration>=1e-12&&duration<=1e6,'duration');const end=this.#time+duration;check(end>this.#time&&end<=1e15,'clock resolution');
  this.#reserve();const work={classifications:0,localSubsteps:0,guardedPrefixes:0,workUnits:0,windows:0,sharedReuses:0};const o=this.#options;
  const charge=n=>{work.workUnits+=n;check(work.workUnits<=o.maxWork,'work budget')};const window=()=>check(++work.windows<=o.maxWindows,'window budget');
  // Pure logical barrier: no graph traversal, no materialization when all trajectories remain valid.
  if(!this.#slow.length&&end<=this.#until){this.#time=end;this.#stats.advances++;this.#stats.fastBarriers++;this.#last=work;this.#journal.push(["advance",duration]);return {time:end,...work}}
  const next=new Map(),resolved=new Map(),ids=end<=this.#until?this.#slow:this.#groups.map((_,i)=>i);
  for(const k of ids){const g=this.#groups[k];let b=this.#branches[k],original=b;if((b.mode==='invariant'||b.mode==='analytic')&&end<=b.until)continue;
   if(resolved.has(original)){next.set(k,resolved.get(original));work.sharedReuses++;continue}
   if(b.mode==='analytic'){window();charge(g.cost);b=classify(materialize(b,this.#time),Math.max(o.horizon,end-this.#time),o.policy);work.classifications++;if((b.mode==='analytic'||b.mode==='invariant')&&end<=b.until){next.set(k,b);resolved.set(original,b);continue}}
   let s=materialize(b,this.#time);
   if(b.mode==='guarded'){window();charge(g.cost);const safe=ballisticHorizon(s)?.horizon??0,dt=end-s.state.time,target=dt<safe?end:Math.min(end,s.state.time+.8*safe);const p=target-s.state.time>=Math.min(dt,o.window)?guardedBallistic(s,target):null;if(p){s=p;work.guardedPrefixes++}}
   // One local solver per numeric branch per transaction. Its force cache survives local windows.
   const w=HydrosStructure.restore(s);let clock=s.state.time,steps=s.state.steps;
   while(clock<end){window();const target=Math.min(end,clock+o.window),dt=target-clock,remaining=Math.floor((o.maxWork-work.workUnits)/g.cost);check(dt>=1e-12&&remaining>=1,'clock or work budget');const r=w.advance(dt,{maxSubsteps:Math.min(L.substeps,remaining)});check(r.time===target,'synchronization');const count=r.steps-steps;charge(g.cost*count);work.localSubsteps+=count;clock=r.time;steps=r.steps}
   s=w.snapshot();if(b.mode==='guarded'){window();charge(g.cost);next.set(k,classify(s,o.horizon,o.policy));work.classifications++}else next.set(k,{mode:'numeric',origin:s,until:end,reason:b.reason});resolved.set(original,next.get(k));
  }
  // Commit only after every branch has completed successfully.
  for(const [k,b] of next)this.#branches[k]=b;this.#time=end;this.#stats.advances++;for(const k of ['classifications','localSubsteps','guardedPrefixes'])this.#stats[k]+=work[k];this.#last=work;this.#journal.push(["advance",duration]);if(work.classifications)this.#refresh();return {time:end,...work};
 }
}
