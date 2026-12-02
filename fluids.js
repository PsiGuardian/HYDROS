import {validateFluid} from './matter.js';
export const FLUIDS_PORT_VERSION=1;
const check=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS fluids: '+msg)};
const finite=(x,msg)=>{check(Number.isFinite(x),msg);return x};
const bounded=(x,lo,hi,msg)=>{check(Number.isFinite(x)&&x>=lo&&x<=hi,msg);return x};
const size=x=>{check(Number.isInteger(x)&&x>=8&&x<=128&&(x&(x-1))===0,'grid size must be a power of two in 8..128');return x};
const array=(a,n,name)=>{check(Array.isArray(a)&&a.length===n,'shape '+name);const b=Float64Array.from(Array.from(a,x=>finite(x,name)));return b};
const vector=(a,name)=>Array.from(array(a,2,name),x=>bounded(x,-1e9,1e9,name));
const zeros=n=>new Float64Array(n);
const maxabs=a=>{let m=0;for(const x of a)m=Math.max(m,Math.abs(x));return m};
const sum=a=>a.reduce((s,x)=>s+x,0);
// Radix-2 Fourier transform of a strided line; inverse normalization per dimension.
function fftLine(r,i,offset,stride,n,inverse){
 for(let j=1,k=0;j<n;j++){let bit=n>>1;for(;k&bit;bit>>=1)k^=bit;k^=bit;if(j<k){const a=offset+j*stride,b=offset+k*stride;[r[a],r[b]]=[r[b],r[a]];[i[a],i[b]]=[i[b],i[a]]}}
 for(let len=2;len<=n;len*=2){const angle=(inverse?2:-2)*Math.PI/len,cr=Math.cos(angle),ci=Math.sin(angle);for(let start=0;start<n;start+=len){let wr=1,wi=0;for(let j=0;j<len/2;j++){const a=offset+(start+j)*stride,b=a+len/2*stride;const tr=wr*r[b]-wi*i[b],ti=wr*i[b]+wi*r[b],ar=r[a],ai=i[a];r[a]=ar+tr;i[a]=ai+ti;r[b]=ar-tr;i[b]=ai-ti;[wr,wi]=[wr*cr-wi*ci,wr*ci+wi*cr]}}}
 if(inverse)for(let j=0;j<n;j++){r[offset+j*stride]/=n;i[offset+j*stride]/=n}
}
/** 2D periodic, constant-density MAC finite volumes, SI units, uniform thickness. */
export class HydrosFluids{
 #c;#s;#n;#dx;#dy;#e;#w;#north;#south;#lambda;#factor;
 constructor(config){
  check(config&&typeof config==='object'&&!Array.isArray(config),'config');
  const allowed=['nx','ny','lengthX','lengthY','depth','density','viscosity','acceleration','u','v'];check(Object.keys(config).every(k=>allowed.includes(k)),'unknown config field');
  const nx=size(config.nx??32),ny=size(config.ny??nx),n=nx*ny;this.#n=n;
  const lengthX=bounded(config.lengthX??2*Math.PI,1e-6,1e6,'lengthX'),lengthY=bounded(config.lengthY??lengthX,1e-6,1e6,'lengthY'),depth=bounded(config.depth??1,1e-6,1e6,'depth'),density=bounded(config.density??1,1e-9,1e9,'density'),viscosity=bounded(config.viscosity??.01,0,1e6,'kinematic viscosity');
  const acceleration=vector(config.acceleration??[0,0],'acceleration'),u=array(config.u??Array(n).fill(0),n,'u'),v=array(config.v??Array(n).fill(0),n,'v');
  this.#c={nx,ny,lengthX,lengthY,depth,density,viscosity,acceleration,u:Array.from(u),v:Array.from(v)};this.#dx=lengthX/nx;this.#dy=lengthY/ny;this.#factor=density*this.#dx*this.#dy*depth;
  this.#e=new Int32Array(n);this.#w=new Int32Array(n);this.#north=new Int32Array(n);this.#south=new Int32Array(n);this.#lambda=zeros(n);
  for(let y=0;y<ny;y++)for(let x=0;x<nx;x++){const k=y*nx+x;this.#e[k]=y*nx+(x+1)%nx;this.#w[k]=y*nx+(x+nx-1)%nx;this.#north[k]=((y+1)%ny)*nx+x;this.#south[k]=((y+ny-1)%ny)*nx+x;this.#lambda[k]=-4*(Math.sin(Math.PI*x/nx)**2/this.#dx**2+Math.sin(Math.PI*y/ny)**2/this.#dy**2)}
  check(maxabs(u)<=1e9&&maxabs(v)<=1e9,'input velocity bound');const inputEnergy=this.#energy(u,v);this.#project(u,v);const initialEnergy=this.#energy(u,v);this.#s={u,v,time:0,steps:0,acceleration:acceleration.slice(),initialEnergy,inputEnergy,work:0,dissipation:0};this.assert();
 }
 #fft(r,i,inverse){const {nx,ny}=this.#c;for(let y=0;y<ny;y++)fftLine(r,i,y*nx,1,nx,inverse);for(let x=0;x<nx;x++)fftLine(r,i,x,nx,ny,inverse)}
 #div(u,v){const d=zeros(this.#n);for(let k=0;k<this.#n;k++)d[k]=(u[k]-u[this.#w[k]])/this.#dx+(v[k]-v[this.#south[k]])/this.#dy;return d}
 #project(u,v){const p=this.#div(u,v),i=zeros(this.#n);this.#fft(p,i,false);p[0]=i[0]=0;for(let k=1;k<this.#n;k++){p[k]/=this.#lambda[k];i[k]/=this.#lambda[k]}this.#fft(p,i,true);for(let k=0;k<this.#n;k++){u[k]-=(p[this.#e[k]]-p[k])/this.#dx;v[k]-=(p[this.#north[k]]-p[k])/this.#dy}return p}
 #energy(u,v){let a=0;for(let k=0;k<this.#n;k++)a+=u[k]**2+v[k]**2;return finite(.5*this.#factor*a,'kinetic energy')}
 #rhs(u,v,a){const r=zeros(this.#n),s=zeros(this.#n),dx=this.#dx,dy=this.#dy,nu=this.#c.viscosity;let work=0,diss=0;
  for(let k=0;k<this.#n;k++){
   const e=this.#e[k],w=this.#w[k],n=this.#north[k],b=this.#south[k],wn=this.#north[w],be=this.#e[b];
   const uv=.25*(u[k]+u[n])*(v[k]+v[e]);
   const advU=((u[k]+u[e])**2-(u[w]+u[k])**2)/4/dx+(uv-.25*(u[b]+u[k])*(v[b]+v[be]))/dy;
   const advV=(uv-.25*(u[w]+u[wn])*(v[w]+v[k]))/dx+((v[k]+v[n])**2-(v[b]+v[k])**2)/4/dy;
   const lapU=(u[e]-2*u[k]+u[w])/dx**2+(u[n]-2*u[k]+u[b])/dy**2,lapV=(v[e]-2*v[k]+v[w])/dx**2+(v[n]-2*v[k]+v[b])/dy**2;
   r[k]=-advU+nu*lapU+a[0];s[k]=-advV+nu*lapV+a[1];work+=u[k]*a[0]+v[k]*a[1];diss+=((u[e]-u[k])**2+(v[e]-v[k])**2)/dx**2+((u[n]-u[k])**2+(v[n]-v[k])**2)/dy**2;
  }
  const p=this.#project(r,s);return {r,s,p,work:finite(work*this.#factor,'power'),diss:finite(nu*diss*this.#factor,'viscous power')};
 }
 #rate(u,v){return finite(maxabs(u)/this.#dx+maxabs(v)/this.#dy+2*this.#c.viscosity*(1/this.#dx**2+1/this.#dy**2),'CFL rate')}
 #assertState(s){check(s&&Number.isSafeInteger(s.steps)&&s.steps>=0&&Number.isFinite(s.time)&&s.time>=0&&(s.steps===0)===(s.time===0),'clock');for(const a of [s.u,s.v])check(a instanceof Float64Array&&a.length===this.#n&&a.every(x=>Number.isFinite(x)&&Math.abs(x)<=1e9),'velocity state');vector(s.acceleration,'acceleration');for(const k of ['initialEnergy','inputEnergy','work','dissipation'])finite(s[k],k);check(s.initialEnergy>=0&&s.inputEnergy>=0&&s.dissipation>=0,'energy ledger');const d=maxabs(this.#div(s.u,s.v)),scale=Math.max(1,maxabs(s.u)/this.#dx+maxabs(s.v)/this.#dy);check(d<=1e-10*scale,'velocity not solenoidal');finite(this.#energy(s.u,s.v)-s.initialEnergy-s.work+s.dissipation,'energy residual');this.#rate(s.u,s.v);}
 assert(){this.#assertState(this.#s);return true}
 setAcceleration(a){this.#s.acceleration=vector(a,'acceleration')}
 #advance(s,h){const {u,v,acceleration:a}=s;const a0=this.#rhs(u,v,a),u1=u.map((x,k)=>x+h*a0.r[k]),v1=v.map((x,k)=>x+h*a0.s[k]);check(h*this.#rate(u1,v1)<=.5,'CFL stage 1');const a1=this.#rhs(u1,v1,a);const u2=u.map((x,k)=>.75*x+.25*(u1[k]+h*a1.r[k])),v2=v.map((x,k)=>.75*x+.25*(v1[k]+h*a1.s[k]));check(h*this.#rate(u2,v2)<=.5,'CFL stage 2');const a2=this.#rhs(u2,v2,a);s.u=u.map((x,k)=>x/3+2/3*(u2[k]+h*a2.r[k]));s.v=v.map((x,k)=>x/3+2/3*(v2[k]+h*a2.s[k]));check(h*this.#rate(s.u,s.v)<=.5,'CFL final stage');this.#project(s.u,s.v);s.work+=h*(a0.work+a1.work+4*a2.work)/6;s.dissipation+=h*(a0.diss+a1.diss+4*a2.diss)/6;s.steps++;}
 /** Atomic bounded adaptive substeps, optional maximum dt for convergence tests. */
 step(duration,{maxDt=duration,maxSubsteps=2048}={}){bounded(duration,Number.MIN_VALUE,1e6,'duration');bounded(maxDt,Number.MIN_VALUE,1e6,'maxDt');check(Number.isInteger(maxSubsteps)&&maxSubsteps>=1&&maxSubsteps<=2048,'substep budget');const s={...this.#s,u:this.#s.u.slice(),v:this.#s.v.slice()};const end=s.time+duration;check(Number.isFinite(end)&&end>s.time,'clock resolution');let count=0,minDt=Infinity,maxUsedDt=0;
  while(s.time<end){check(count<maxSubsteps&&(count+1)*this.#n<=2097152&&Number.isSafeInteger(s.steps+1),'work budget');const remaining=end-s.time,rate=this.#rate(s.u,s.v),accRate=Math.abs(s.acceleration[0])/this.#dx+Math.abs(s.acceleration[1])/this.#dy;const h=Math.min(remaining,maxDt,.25/(rate||Number.MIN_VALUE),accRate?Math.sqrt(.125/accRate):Infinity);check(h>0&&s.time+h>s.time,'clock resolution');this.#advance(s,h);s.time=h===remaining?end:s.time+h;count++;minDt=Math.min(minDt,h);maxUsedDt=Math.max(maxUsedDt,h)}
  this.#assertState(s);this.#s=s;return {substeps:count,minDt,maxDt:maxUsedDt,report:this.report()};
 }
 fields(){const s=this.#s,p=this.#rhs(s.u,s.v,s.acceleration).p,omega=zeros(this.#n);for(let k=0;k<this.#n;k++)omega[k]=(s.v[this.#e[k]]-s.v[k])/this.#dx-(s.u[this.#north[k]]-s.u[k])/this.#dy;return {u:Array.from(s.u),v:Array.from(s.v),pressure:Array.from(p,x=>finite(x*this.#c.density,'pressure')),vorticity:Array.from(omega),divergence:Array.from(this.#div(s.u,s.v))}}
 /** Detached lightweight diagnostics; no field copies or extra pressure solve. */
 report(){const s=this.#s,c=this.#c,d=this.#div(s.u,s.v);let enstrophy=0,maxVorticity=0;for(let k=0;k<this.#n;k++){const w=(s.v[this.#e[k]]-s.v[k])/this.#dx-(s.u[this.#north[k]]-s.u[k])/this.#dy;enstrophy+=w*w;maxVorticity=Math.max(maxVorticity,Math.abs(w))}const kinetic=this.#energy(s.u,s.v);return {version:FLUIDS_PORT_VERSION,time:s.time,steps:s.steps,grid:{nx:c.nx,ny:c.ny,dx:this.#dx,dy:this.#dy,lengthX:c.lengthX,lengthY:c.lengthY,depth:c.depth},density:c.density,viscosity:c.viscosity,acceleration:s.acceleration.slice(),mass:this.#factor*this.#n,momentum:[sum(s.u)*this.#factor,sum(s.v)*this.#factor],divergence:{max:maxabs(d),rms:Math.sqrt(sum(d.map(x=>x*x))/this.#n)},maxVorticity,enstrophy:.5*enstrophy*this.#dx*this.#dy,energy:{kinetic,initial:s.initialEnergy,input:s.inputEnergy,initialProjectionLoss:s.inputEnergy-s.initialEnergy,externalWork:s.work,viscousDissipation:s.dissipation,residual:kinetic-s.initialEnergy-s.work+s.dissipation},maxSuggestedDt:this.#rate(s.u,s.v)? .25/this.#rate(s.u,s.v):null}}
 /** One-way sample for MATTER; temperature is supplied by the host, not solved. */
 sampleMatter(x,y,temperature){check(Number.isInteger(x)&&x>=0&&x<this.#c.nx&&Number.isInteger(y)&&y>=0&&y<this.#c.ny,'cell index');const k=y*this.#c.nx+x,s=this.#s;return validateFluid({density:this.#c.density,viscosity:this.#c.density*this.#c.viscosity,temperature,velocity:[.5*(s.u[k]+s.u[this.#w[k]]),.5*(s.v[k]+s.v[this.#south[k]]),0]})}
 snapshot(){return {version:FLUIDS_PORT_VERSION,config:structuredClone(this.#c),state:{...this.#s,acceleration:this.#s.acceleration.slice(),u:Array.from(this.#s.u),v:Array.from(this.#s.v)}}}
 static restore(snapshot){check(snapshot?.version===FLUIDS_PORT_VERSION,'snapshot version');const w=new HydrosFluids(snapshot.config),s=snapshot.state;check(s&&s.initialEnergy===w.#s.initialEnergy&&s.inputEnergy===w.#s.inputEnergy,'initial energy mismatch');check(Object.keys(s).length===9&&['u','v','time','steps','acceleration','initialEnergy','inputEnergy','work','dissipation'].every(k=>Object.hasOwn(s,k)),'snapshot state shape');const next={...s,u:array(s.u,w.#n,'u'),v:array(s.v,w.#n,'v'),acceleration:vector(s.acceleration,'acceleration')};w.#assertState(next);w.#s=next;return w}
}
/** Sample a known analytical solution at the actual MAC face coordinates. */
export function taylorGreen(nx=32,{length=2*Math.PI,amplitude=1,viscosity=.01,time=0,density=1}={}){size(nx);bounded(length,1e-6,1e6,'length');finite(amplitude,'amplitude');bounded(viscosity,0,1e6,'viscosity');bounded(time,0,1e6,'time');bounded(density,1e-9,1e9,'density');const u=[],v=[],pressure=[],k=2*Math.PI/length,A=amplitude*Math.exp(-2*viscosity*k*k*time),h=2*Math.PI/nx;for(let j=0;j<nx;j++)for(let i=0;i<nx;i++){const x=(i+.5)*h,y=(j+.5)*h;u.push(A*Math.sin(x+h/2)*Math.cos(y));v.push(-A*Math.cos(x)*Math.sin(y+h/2));pressure.push(density*A*A/4*(Math.cos(2*x)+Math.cos(2*y)))}return {u,v,pressure}}
