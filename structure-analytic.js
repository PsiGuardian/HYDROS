import {HydrosStructure} from './structure.js';
/** ANALYTIC v1: direct continuous-time solutions, NOT bitwise Verlet replay. */
export const ANALYTIC_PORT_VERSION=1;
const check=(x,m)=>{if(!x)throw new RangeError('HYDROS analytic: '+m)};
const sum=x=>x.reduce((a,b)=>a+b,0);
const dot=(a,b)=>sum(a.map((x,i)=>x*b[i]));
const MAX=1e15, PHASE=1e6;
// Conservative engineering guard, not an interval-arithmetic certificate.
const margin=(...x)=>128*Number.EPSILON*Math.max(1,...x.map(Math.abs));
const bound=(x)=>Number.isFinite(x)&&Math.abs(x)<MAX-margin(MAX);
const reject=(reason,node=null,bar=null)=>({admissible:false,reason,node,bar});
function plan(snap,duration){
 const {config:c,state:s}=snap;
 if(c.damping!==0)return reject('damping');
 if(c.hinges.length||c.contactPairs.length||c.planes.length)return reject('contact-or-hinge');
 if(s.brokenAt.some(t=>t!==null))return reject('existing-fracture');
 const incident=c.nodes.map(()=>[]);
 for(let i=0;i<c.bars.length;i++){const b=c.bars[i];incident[b.a].push(i);incident[b.b].push(i)}
 const parts=[];
 for(let i=0;i<c.nodes.length;i++){
  const n=c.nodes[i];if(n.fixed)continue;
  const F=s.loads[i].map((x,j)=>x+n.mass*c.gravity[j]),a=F.map(x=>x/n.mass),x=s.x[i],v=s.v[i];
  if(!F.every(Number.isFinite)||!a.every(Number.isFinite))return reject('nonfinite-force',i);
  if(incident[i].length===0){
   const xmax=x.map((z,j)=>Math.abs(z)+Math.abs(v[j])*duration+.5*Math.abs(a[j])*duration**2),vmax=v.map((z,j)=>Math.abs(z)+Math.abs(a[j])*duration);
   if(![...xmax,...vmax].every(bound))return reject('state-bound',i);
   parts.push({kind:'ballistic',node:i,F,a});continue;
  }
  if(incident[i].length!==1)return reject('coupled-mobile-node',i);
  const bi=incident[i][0],b=c.bars[bi],anchor=b.a===i?b.b:b.a;
  if(!c.nodes[anchor].fixed)return reject('mobile-anchor',i,bi);
  const ref=n.position.map((z,j)=>z-c.nodes[anchor].position[j]),axes=[0,1,2].filter(j=>ref[j]!==0);
  if(axes.length!==1)return reject('non-axis-aligned-reference',i,bi);
  const axis=axes[0],sign=Math.sign(ref[axis]),L=Math.abs(ref[axis]);
  if([0,1,2].some(j=>j!==axis&&(x[j]!==s.x[anchor][j]||v[j]!==0||F[j]!==0)))return reject('transverse-motion-or-load',i,bi);
  const k=b.young*b.area/L,w=Math.sqrt(k/n.mass),q=sign*(x[axis]-s.x[anchor][axis])-L,p=sign*v[axis],eq=sign*F[axis]/k,phase=w*duration;
  if(![k,w,q,p,eq,phase].every(Number.isFinite)||w<=0||phase>PHASE)return reject('frequency-or-phase-bound',i,bi);
  // Entire orbit envelope: deliberately refuse even if the unsafe extremum lies beyond this interval.
  const A=Math.hypot(q-eq,p/w),m=margin(L,q,eq,A,x[axis],s.x[anchor][axis]),lo=L+eq-A-m,hi=L+eq+A+m;
  if(![lo,hi,A,m].every(Number.isFinite)||lo<=Math.max(1e-12,L*1e-4)+m)return reject('possible-collapse',i,bi);
  const minStress=b.young*(lo/L-1),maxStress=b.young*(hi/L-1),sm=margin(b.young,minStress,maxStress);
  if(![minStress,maxStress,sm].every(Number.isFinite))return reject('stress-bound',i,bi);
  if((b.tensileLimit!==null&&maxStress+sm>=b.tensileLimit)||(b.compressiveLimit!==null&&-minStress+sm>=b.compressiveLimit))return reject('possible-fracture',i,bi);
  if(!bound(Math.abs(s.x[anchor][axis])+hi)||!bound(w*A))return reject('state-bound',i,bi);
  parts.push({kind:'axial',node:i,bar:bi,anchor,axis,sign,L,w,q,p,eq,phase,F,lengthEnvelope:[lo,hi],stressEnvelope:[minStress,maxStress]});
 }
 return {admissible:true,reason:null,parts,fixed:c.nodes.length-parts.length};
}
function prepare(snapshot,duration){
 check(Number.isFinite(duration)&&duration>=1e-12&&duration<=1e6,'duration');
 const world=HydrosStructure.restore(snapshot),snap=world.snapshot(),end=snap.state.time+duration;
 check(end>snap.state.time&&end<=MAX,'clock resolution');
 // Use represented clock difference, so a rounded clock does not claim an inconsistent duration.
 const elapsed=end-snap.state.time;
 return {world,snap,end,elapsed,certificate:plan(snap,elapsed)};
}
export function inspectAnalytic(snapshot,duration){return prepare(snapshot,duration).certificate}
function evaluate(part,s,t){
 const i=part.node,x=s.x[i].slice(),v=s.v[i].slice();
 if(t===0)return {position:x,velocity:v};
 if(part.kind==='ballistic')return {position:x.map((z,j)=>z+t*(v[j]+.5*part.a[j]*t)),velocity:v.map((z,j)=>z+part.a[j]*t)};
 const {axis,sign,L,w,q,p,eq,anchor}=part,phase=w*t,si=Math.sin(phase),co=Math.cos(phase);
 const q1=q-2*(q-eq)*Math.sin(phase/2)**2+p/w*si;
 const p1=p*co-w*(q-eq)*si;
 x[axis]=s.x[anchor][axis]+sign*(L+q1);v[axis]=sign*p1;
 return {position:x,velocity:v};
}
/** Immutable, random-access trajectory. One admission check for the entire horizon.
 * Queries do not commit a physical state or an inventory. */
export function compileAnalytic(snapshot,horizon){
 const {snap,elapsed,certificate}=prepare(snapshot,horizon);
 if(!certificate.admissible)return {admissible:false,certificate};
 const parts=new Map(certificate.parts.map(p=>[p.node,p]));
 return Object.freeze({admissible:true,horizon:elapsed,certificate:structuredClone(certificate),sample(node,t){
  check(Number.isSafeInteger(node)&&node>=0&&node<snap.config.nodes.length,'node');
  check(Number.isFinite(t)&&t>=0&&t<=elapsed,'outside admitted horizon');
  const p=parts.get(node);return p?evaluate(p,snap.state,t):{position:snap.state.x[node].slice(),velocity:snap.state.v[node].slice()};
 }});
}
/** Stateless atomic transaction. No mutation of input. Numeric fallback is explicit. */
export function advanceAnalytic(snapshot,duration,options={}){
 check(options&&typeof options==='object'&&!Array.isArray(options)&&Object.keys(options).every(k=>k==='fallback'||k==='numericOptions'),'options');
 const fallback=options.fallback??'reject';check(['reject','numeric'].includes(fallback),'fallback');
 const {world,snap,end,elapsed,certificate}=prepare(snapshot,duration);
 if(!certificate.admissible){
  if(fallback==='reject')return {mode:'rejected',certificate,snapshot:null,report:null};
  world.advance(duration,options.numericOptions);return {mode:'numeric',certificate,snapshot:world.snapshot(),report:world.report()};
 }
 const s=snap.state;
 for(const part of certificate.parts){const i=part.node,x=s.x[i].slice(),next=evaluate(part,s,elapsed);
  s.x[i]=next.position;s.v[i]=next.velocity;
  s.externalWork+=dot(part.F,s.x[i].map((z,j)=>z-x[j]));
 }
 s.time=end; // steps counts historical numerical substeps only; no fabricated Verlet steps.
 const next=HydrosStructure.restore(snap);next.assert();
 return {mode:'analytic',certificate,snapshot:next.snapshot(),report:next.report()};
}
