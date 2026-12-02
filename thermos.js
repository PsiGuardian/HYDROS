/** Cell-centred conservative thermal finite volumes. All physical quantities in SI. */
export const THERMOS_PORT_VERSION=1;
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS thermos: '+m)};
const finite=(x,m)=>{check(Number.isFinite(x),m);return x};
const bound=(x,a,b,m)=>{check(Number.isFinite(x)&&x>=a&&x<=b,m);return x};
const int=(x,a,b,m)=>{check(Number.isSafeInteger(x)&&x>=a&&x<=b,m);return x};
const keys=(o,ks)=>{check(o&&typeof o==='object'&&!Array.isArray(o)&&Object.keys(o).every(k=>ks.includes(k)),'unexpected fields')};
const field=(v,n,a,b,m)=>{const arr=Array.isArray(v)?v:Array(n).fill(v);check(arr.length===n,m+' shape');return Float64Array.from(Array.from(arr,x=>bound(x,a,b,m)))};
const sum=a=>a.reduce((s,x)=>s+x,0);
const MAX=1e9;
export class HydrosThermos{
 #c;#s;#n;#dx;#dy;#vol;#cap;#edges;#conduct;#adv;#boundary;
 constructor(config={}){
  keys(config,['nx','ny','lengthX','lengthY','depth','density','heatCapacity','conductivity','temperature','boundary','power','boundaryFlux','u','v']);
  const nx=int(config.nx??32,2,128,'nx'),ny=int(config.ny??nx,2,128,'ny'),n=nx*ny;this.#n=n;
  const lengthX=bound(config.lengthX??1,1e-6,1e6,'lengthX'),lengthY=bound(config.lengthY??lengthX,1e-6,1e6,'lengthY'),depth=bound(config.depth??1,1e-6,1e6,'depth');
  this.#dx=lengthX/nx;this.#dy=lengthY/ny;this.#vol=this.#dx*this.#dy*depth;
  const density=field(config.density??1,n,1e-9,MAX,'density'),heatCapacity=field(config.heatCapacity??1,n,1e-9,MAX,'specific heat'),conductivity=field(config.conductivity??0.01,n,0,MAX,'conductivity'),temperature=field(config.temperature??293.15,n,0,MAX,'temperature');
  this.#cap=density.map((x,i)=>finite(x*heatCapacity[i]*this.#vol,'cell heat capacity'));
  const boundary=config.boundary??'insulated';check(['periodic','insulated'].includes(boundary),'boundary');
  this.#c={nx,ny,lengthX,lengthY,depth,density:Array.from(density),heatCapacity:Array.from(heatCapacity),conductivity:Array.from(conductivity),temperature:Array.from(temperature),boundary};
  this.#edges=[];this.#conduct=new Float64Array(n);const add=(a,b,area,dist,axis)=>{const x=conductivity[a],y=conductivity[b],g=(x&&y?2*x*y/(x+y):0)*area/dist;finite(g,'conductance');this.#edges.push({a,b,g,area,axis});this.#conduct[a]+=g;this.#conduct[b]+=g};
  for(let y=0;y<ny;y++)for(let x=0;x<nx;x++){const a=y*nx+x;if(x+1<nx||boundary==='periodic')add(a,y*nx+(x+1)%nx,this.#dy*depth,this.#dx,'u');if(y+1<ny||boundary==='periodic')add(a,((y+1)%ny)*nx+x,this.#dx*depth,this.#dy,'v')}
  this.#s={temperature,time:0,steps:0,power:field(config.power??0,n,-MAX,MAX,'power'),boundaryFlux:[0,0,0,0],u:new Float64Array(n),v:new Float64Array(n),initial:this.#energy(temperature),sourceHeat:0,boundaryHeat:0,recoveredHeat:0};
  this.setBoundaryFlux(config.boundaryFlux??[0,0,0,0]);this.setVelocity(config.u??Array(n).fill(0),config.v??Array(n).fill(0));this.assert();
 }
 #energy(T){return finite(T.reduce((s,t,i)=>s+t*this.#cap[i],0),'thermal energy')}
 #velocity(u,v){u=field(u,this.#n,-MAX,MAX,'u');v=field(v,this.#n,-MAX,MAX,'v');const moving=u.some(x=>x!==0)||v.some(x=>x!==0);if(moving){check(this.#c.boundary==='periodic','advection requires periodic boundaries');check(this.#cap.every(x=>x===this.#cap[0]),'advection requires uniform volumetric heat capacity');const {nx,ny}=this.#c;let max=0,scale=1;for(let y=0;y<ny;y++)for(let x=0;x<nx;x++){const i=y*nx+x,w=y*nx+(x+nx-1)%nx,s=((y+ny-1)%ny)*nx+x;max=Math.max(max,Math.abs((u[i]-u[w])/this.#dx+(v[i]-v[s])/this.#dy));scale=Math.max(scale,Math.abs(u[i])/this.#dx+Math.abs(v[i])/this.#dy)}check(max<=1e-10*scale,'velocity not solenoidal')};return {u,v}}
 #rates(s){const b=new Float64Array(this.#n),a=new Float64Array(this.#n);const {nx,ny,depth}=this.#c;for(let y=0;y<ny;y++)for(let x=0;x<nx;x++){const i=y*nx+x;b[i]=((x===0?s.boundaryFlux[0]:0)+(x===nx-1?s.boundaryFlux[1]:0))*this.#dy*depth+((y===0?s.boundaryFlux[2]:0)+(y===ny-1?s.boundaryFlux[3]:0))*this.#dx*depth}for(const e of this.#edges){const f=s[e.axis][e.a]*e.area*(this.#cap[0]/this.#vol);if(f>=0)a[e.a]+=f;else a[e.b]-=f}let rate=0;for(let i=0;i<this.#n;i++)rate=Math.max(rate,(this.#conduct[i]+a[i])/this.#cap[i]);return {b,rate:finite(rate,'stability rate'),source:finite(sum(s.power),'total source power'),boundary:finite(sum(b),'total boundary power')}}
 #rhs(T,s,b){const r=s.power.map((p,i)=>p+b[i]);for(const e of this.#edges){const f=s[e.axis][e.a]*e.area*(this.#cap[0]/this.#vol);const q=e.g*(T[e.a]-T[e.b])+f*(f>=0?T[e.a]:T[e.b]);r[e.a]-=q;r[e.b]+=q}return r.map((x,i)=>x/this.#cap[i])}
 #validT(T){check(T.length===this.#n&&T.every(x=>Number.isFinite(x)&&x>=0&&x<=MAX),'invalid temperature; step rejected')}
 #assert(s){this.#validT(s.temperature);check(Number.isFinite(s.time)&&s.time>=0&&Number.isSafeInteger(s.steps)&&s.steps>=0&&(s.steps===0)===(s.time===0),'clock');for(const k of ['initial','sourceHeat','boundaryHeat','recoveredHeat'])finite(s[k],k);check(s.initial>=0&&s.recoveredHeat>=0,'energy ledger');field(Array.from(s.power),this.#n,-MAX,MAX,'power');this.#validateFlux(s.boundaryFlux);this.#velocity(Array.from(s.u),Array.from(s.v));finite(this.#energy(s.temperature)-s.initial-s.sourceHeat-s.boundaryHeat-s.recoveredHeat,'energy residual');this.#rates(s)}
 #validateFlux(a){check(Array.isArray(a)&&a.length===4,'boundaryFlux shape');a.forEach(x=>bound(x,-MAX,MAX,'boundary flux'));check(this.#c.boundary!=='periodic'||a.every(x=>x===0),'periodic domain has no exterior flux');return a.slice()}
 assert(){this.#assert(this.#s);return true}
 setPower(power){const p=field(power,this.#n,-MAX,MAX,'power');this.#s.power=p}
 setBoundaryFlux(flux){this.#s.boundaryFlux=this.#validateFlux(flux)}
 setVelocity(u,v){const a=this.#velocity(u,v);Object.assign(this.#s,a)}
 /** Explicit heat import from a host-owned dissipation ledger, one joule array per cell. */
 addRecoveredHeat(joules){const j=field(joules,this.#n,0,1e30,'recovered heat'),s={...this.#s,temperature:this.#s.temperature.map((t,i)=>t+j[i]/this.#cap[i]),recoveredHeat:this.#s.recoveredHeat+sum(j)};this.#assert(s);this.#s=s;return this.report()}
 /** SSPRK2; first-order upwind advection, second-order central conduction. */
 step(duration,{maxDt=duration,maxSubsteps=4096}={}){bound(duration,Number.MIN_VALUE,1e6,'duration');bound(maxDt,Number.MIN_VALUE,1e6,'maxDt');int(maxSubsteps,1,4096,'substep budget');const s={...this.#s},end=s.time+duration;check(Number.isFinite(end)&&end>s.time,'clock resolution');const r=this.#rates(s);let count=0;while(s.time<end){check(count<maxSubsteps&&(count+1)*this.#n<=4194304&&Number.isSafeInteger(s.steps+1),'work budget');const remaining=end-s.time,h=Math.min(remaining,maxDt,r.rate ? .9/r.rate : Infinity);check(h>0&&s.time+h>s.time,'clock resolution');const T=s.temperature,d=this.#rhs(T,s,r.b),T1=T.map((t,i)=>t+h*d[i]);this.#validT(T1);const d1=this.#rhs(T1,s,r.b);s.temperature=T.map((t,i)=>.5*t+.5*(T1[i]+h*d1[i]));this.#validT(s.temperature);s.sourceHeat+=h*r.source;s.boundaryHeat+=h*r.boundary;s.steps++;count++;s.time=h===remaining?end:s.time+h}this.#assert(s);this.#s=s;return {substeps:count,report:this.report()}}
 fields(){return {temperature:Array.from(this.#s.temperature)}}
 sample(x,y){int(x,0,this.#c.nx-1,'x');int(y,0,this.#c.ny-1,'y');return this.#s.temperature[y*this.#c.nx+x]}
 report(){const s=this.#s,c=this.#c,energy=this.#energy(s.temperature),rates=this.#rates(s);let min=Infinity,max=-Infinity;for(const t of s.temperature){min=Math.min(min,t);max=Math.max(max,t)}return {version:THERMOS_PORT_VERSION,time:s.time,steps:s.steps,grid:{nx:c.nx,ny:c.ny,lengthX:c.lengthX,lengthY:c.lengthY,depth:c.depth,dx:this.#dx,dy:this.#dy},boundary:c.boundary,mass:sum(c.density)*this.#vol,heatCapacity:sum(this.#cap),temperature:{min,max,mean:energy/sum(this.#cap)},energy:{thermal:energy,initial:s.initial,sourceHeat:s.sourceHeat,boundaryHeat:s.boundaryHeat,recoveredHeat:s.recoveredHeat,residual:energy-s.initial-s.sourceHeat-s.boundaryHeat-s.recoveredHeat},maxSuggestedDt:rates.rate ? .9/rates.rate : null}}
 snapshot(){const s=this.#s;return {version:THERMOS_PORT_VERSION,config:structuredClone(this.#c),state:{...s,temperature:Array.from(s.temperature),power:Array.from(s.power),boundaryFlux:s.boundaryFlux.slice(),u:Array.from(s.u),v:Array.from(s.v)}}}
 static restore(snapshot){check(snapshot?.version===THERMOS_PORT_VERSION,'snapshot version');const w=new HydrosThermos(snapshot.config),s=snapshot.state;const names=['temperature','time','steps','power','boundaryFlux','u','v','initial','sourceHeat','boundaryHeat','recoveredHeat'];keys(s,names);check(names.every(k=>Object.hasOwn(s,k))&&s.initial===w.#s.initial,'snapshot fields / initial energy');const n=w.#n;check(['temperature','power','u','v'].every(k=>Array.isArray(s[k])&&s[k].length===n),'snapshot array shape');const next={...s,temperature:field(s.temperature,n,0,MAX,'temperature'),power:field(s.power,n,-MAX,MAX,'power'),...w.#velocity(s.u,s.v),boundaryFlux:w.#validateFlux(s.boundaryFlux)};w.#assert(next);w.#s=next;return w}
}
