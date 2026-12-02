import {evaluateDesign} from './matter.js';
export const MECHANICS_PORT_VERSION=1;
const check=(x,m)=>{if(!x)throw new RangeError('HYDROS mechanics: '+m);};
const copy=x=>structuredClone(x);
const zero=()=>[0,0,0];
const vec=(x,m)=>{check(Array.isArray(x)&&x.length===3&&Array.from(x).every(Number.isFinite),m);return x.slice();};
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const finite=(x,m)=>{check(Number.isFinite(x),m);return x;};
const positive=(x,m)=>{check(Number.isFinite(x)&&x>0,m);return x;};
const index=(x,n)=>Number.isInteger(x)&&x>=0&&x<n;
const norm2=x=>dot(x,x);
const sum=xs=>xs.reduce((a,b)=>a+b,0);
/** Reference-geometry, small-displacement, pin-jointed axial truss. SI units. */
export class HydrosMechanics {
 #config; #nodes; #bars; #state; #omega;
 constructor(config){
  check(config&&Array.isArray(config.nodes)&&config.nodes.length>=1&&config.nodes.length<=4096&&Array.isArray(config.bars)&&config.bars.length<=16384,'topology');
  const gravity=vec(config.gravity??zero(),'gravity'), damping=config.damping??0;
  check(Number.isFinite(damping)&&damping>=0,'damping rate');
  this.#nodes=config.nodes.map(n=>{check(n&&typeof n==='object'&&(n.fixed===undefined||typeof n.fixed==='boolean'),'node');const fixed=n.fixed??false,position=vec(n.position,'position'),mass=positive(n.mass,'mass'),displacement=vec(n.displacement??zero(),'displacement'),velocity=vec(n.velocity??zero(),'velocity'),load=vec(n.load??zero(),'load');check(!fixed||[...displacement,...velocity].every(x=>x===0),'fixed node motion');return {position,mass,fixed,displacement,velocity,load};});
  check(Array.from(this.#nodes).every(Boolean),'sparse nodes');
  const degree=this.#nodes.map(()=>0);
  this.#bars=config.bars.map(b=>{check(b&&index(b.a,this.#nodes.length)&&index(b.b,this.#nodes.length)&&b.a!==b.b,'bar endpoints');const a=this.#nodes[b.a],c=this.#nodes[b.b],d=sub(c.position,a.position),length=positive(Math.hypot(...d),'reference length'),young=positive(b.young,'Young modulus'),area=positive(b.area,'area'),k=positive(young*area/length,'stiffness');degree[b.a]+=k;degree[b.b]+=k;return {a:b.a,b:b.b,young,area,length,k,axis:d.map(x=>x/length)};});
  check(Array.from(this.#bars).every(Boolean),'sparse bars');
  const bound=Math.max(...degree.map((k,i)=>this.#nodes[i].fixed?0:finite(2*k/this.#nodes[i].mass,'frequency bound')));
  this.#omega=Math.sqrt(bound);
  this.#config={nodes:copy(this.#nodes),bars:this.#bars.map(({a,b,young,area})=>({a,b,young,area})),gravity,damping};
  this.#state={time:0,steps:0,u:this.#nodes.map(n=>n.displacement.slice()),v:this.#nodes.map(n=>n.velocity.slice()),loads:this.#nodes.map(n=>n.load.slice()),externalWork:0,dissipation:0,initialEnergy:0};
  this.#state.initialEnergy=this.#energy(this.#state).mechanical;
  this.assert();
 }
 /** Conservative sufficient linear stiffness bound, with explicit accuracy margin. Null = no elastic limit. */
 get maxSubstep(){return this.#omega===0?null:.5/this.#omega;}
 #forces(s){
  const external=this.#nodes.map((n,i)=>s.loads[i].map((x,j)=>finite(x+n.mass*this.#config.gravity[j],'external force'))),f=external.map(v=>v.slice()),bars=[];
  for(const b of this.#bars){const extension=finite(dot(sub(s.u[b.b],s.u[b.a]),b.axis),'extension'),force=finite(b.k*extension,'axial force');for(let j=0;j<3;j++){f[b.a][j]+=force*b.axis[j];f[b.b][j]-=force*b.axis[j];}bars.push({extension,strain:extension/b.length,stress:force/b.area,force,energy:.5*force*extension});}
  check(f.flat().every(Number.isFinite)&&bars.every(b=>Object.values(b).every(Number.isFinite)),'force overflow');return {f,external,bars};
 }
 #energy(s,forces=this.#forces(s)){const kinetic=finite(sum(s.v.map((v,i)=>.5*this.#nodes[i].mass*norm2(v))),'kinetic energy'),elastic=finite(sum(forces.bars.map(b=>b.energy)),'elastic energy');return {kinetic,elastic,mechanical:finite(kinetic+elastic,'mechanical energy')};}
 #assertState(s){const n=this.#nodes.length;check(s&&Number.isSafeInteger(s.steps)&&s.steps>=0&&Number.isFinite(s.time)&&s.time>=0,'clock');for(const k of ['u','v','loads']){check(Array.isArray(s[k])&&s[k].length===n,'state shape');Array.from(s[k]).forEach(v=>vec(v,k));}for(let i=0;i<n;i++)if(this.#nodes[i].fixed)check([...s.u[i],...s.v[i]].every(x=>x===0),'fixed node state');for(const k of ['externalWork','dissipation','initialEnergy'])finite(s[k],k);check(s.dissipation>=0&&s.initialEnergy>=0,'energy ledger');for(let i=0;i<n;i++)for(let j=0;j<3;j++)finite(this.#nodes[i].position[j]+s.u[i][j],'position');for(let j=0;j<3;j++)finite(sum(s.v.map((v,i)=>this.#nodes[i].mass*v[j])),'momentum');const e=this.#energy(s);finite(e.mechanical-s.initialEnergy-s.externalWork+s.dissipation,'energy residual');}
 assert(){this.#assertState(this.#state);return true;}
 setLoad(i,force){check(index(i,this.#nodes.length),'node index');const load=vec(force,'load');const s=copy(this.#state);s.loads[i]=load;this.#assertState(s);this.#state=s;}
 #damp(s,h){if(this.#config.damping===0)return;const factor=Math.exp(-this.#config.damping*h);for(let i=0;i<this.#nodes.length;i++){if(this.#nodes[i].fixed)continue;const v=s.v[i];s.dissipation+=.5*this.#nodes[i].mass*norm2(v)*(-Math.expm1(-2*this.#config.damping*h));s.v[i]=v.map(x=>x*factor);}}
 #advance(s,h){this.#damp(s,h/2);const {f,external}=this.#forces(s);for(let i=0;i<this.#nodes.length;i++){const n=this.#nodes[i];if(n.fixed)continue;for(let j=0;j<3;j++){s.v[i][j]+=.5*h*f[i][j]/n.mass;const du=h*s.v[i][j];s.u[i][j]+=du;s.externalWork+=external[i][j]*du;}}
 const next=this.#forces(s).f;for(let i=0;i<this.#nodes.length;i++)if(!this.#nodes[i].fixed)for(let j=0;j<3;j++)s.v[i][j]+=.5*h*next[i][j]/this.#nodes[i].mass;this.#damp(s,h/2);const nextTime=s.time+h;check(nextTime>s.time,'clock resolution');s.time=nextTime;s.steps++;}
 /** Atomic bounded substepping; input duration in seconds, not game ticks. */
 step(duration,{maxSubsteps=10000}={}){positive(duration,'duration');check(Number.isInteger(maxSubsteps)&&maxSubsteps>=1&&maxSubsteps<=10000,'substep budget');const n=Math.max(1,Math.ceil(duration/(this.maxSubstep??duration)));check(Number.isSafeInteger(n)&&n<=maxSubsteps,'substep budget exceeded');const h=positive(duration/n,'substep');const s=copy(this.#state);check(s.time+duration>s.time&&Number.isSafeInteger(s.steps+n),'clock resolution');for(let i=0;i<n;i++)this.#advance(s,h);this.#assertState(s);this.#state=s;return {substeps:n,dt:h,report:this.report()};}
 report(){const s=this.#state,{f,bars}=this.#forces(s),e=this.#energy(s,{bars});return {version:MECHANICS_PORT_VERSION,time:s.time,steps:s.steps,maxSubstep:this.maxSubstep,omegaBound:this.#omega,nodes:this.#nodes.map((n,i)=>({id:i,mass:n.mass,fixed:n.fixed,position:n.position.map((x,j)=>finite(x+s.u[i][j],'position')),displacement:s.u[i].slice(),velocity:s.v[i].slice(),load:s.loads[i].slice(),reaction:n.fixed?f[i].map(x=>-x):zero()})),bars:bars.map((r,i)=>({id:i,a:this.#bars[i].a,b:this.#bars[i].b,...r})),energy:{...e,initial:s.initialEnergy,externalWork:s.externalWork,dissipation:s.dissipation,residual:e.mechanical-s.initialEnergy-s.externalWork+s.dissipation},momentum:[0,1,2].map(j=>sum(s.v.map((v,i)=>this.#nodes[i].mass*v[j]))),maxAbsStrain:Math.max(0,...bars.map(b=>Math.abs(b.strain)))};}
 snapshot(){return {version:MECHANICS_PORT_VERSION,config:copy(this.#config),state:copy(this.#state)};}
 static restore(snapshot){check(snapshot?.version===MECHANICS_PORT_VERSION,'snapshot version');const w=new HydrosMechanics(snapshot.config);const s=copy(snapshot.state);w.#assertState(s);check(s.initialEnergy===w.#state.initialEnergy,'initial energy mismatch');w.#state=s;return w;}
}
/** Convert MATTER design into an ideal axial bar descriptor; no stock debit or duplicated specimen mass. */
export function specimenBar(design,a,b){const s=evaluateDesign(design);check(Number.isSafeInteger(a)&&a>=0&&Number.isSafeInteger(b)&&b>=0&&a!==b,'specimen endpoints');return {bar:{a,b,young:s.young,area:s.area},referenceLength:s.length,mass:s.mass,stiffness:s.stiffness};}
