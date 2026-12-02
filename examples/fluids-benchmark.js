import {HydrosFluids,taylorGreen} from '../index.js';
import {performance} from 'node:perf_hooks';
import {mkdirSync,writeFileSync} from 'node:fs';
import {cpus} from 'node:os';
const rmse=(a,b)=>Math.sqrt(a.reduce((s,x,i)=>s+(x-b[i])**2,0)/a.length);
const spatial=[],translated=[],temporal=[];
for(const nx of [8,16,32,64,128]){
 const viscosity=.1,density=1,lengthX=2*Math.PI,t=.5,{u,v}=taylorGreen(nx,{viscosity,density});const w=new HydrosFluids({nx,viscosity,density,lengthX,u,v});const start=performance.now();for(let j=0;j<8;j++)w.step(t/8,{maxDt:.01});const elapsedMs=performance.now()-start,f=w.fields(),q=taylorGreen(nx,{viscosity,density,time:t}),r=w.report();spatial.push({nx,steps:r.steps,elapsedMs,velocityRMSE:Math.hypot(rmse(f.u,q.u),rmse(f.v,q.v))/Math.SQRT2,pressureRMSE:rmse(f.pressure,q.pressure),divergenceMax:r.divergence.max,energyResidual:r.energy.residual,mass:r.mass});
}
for(const nx of [8,16,32,64]){
 const viscosity=.02,h=2*Math.PI/nx,t=.5,A=Math.exp(-2*viscosity*t),U=.5,V=-.25,base=taylorGreen(nx),w=new HydrosFluids({nx,viscosity,u:base.u.map(x=>x+U),v:base.v.map(x=>x+V)});w.step(t,{maxDt:.01});let u=[],v=[],p=[];for(let j=0;j<nx;j++)for(let i=0;i<nx;i++){let x=(i+.5)*h-U*t,y=(j+.5)*h-V*t;u.push(U+A*Math.sin(x+h/2)*Math.cos(y));v.push(V-A*Math.cos(x)*Math.sin(y+h/2));p.push(A*A/4*(Math.cos(2*x)+Math.cos(2*y)))}const f=w.fields(),r=w.report();translated.push({nx,steps:r.steps,velocityRMSE:Math.hypot(rmse(f.u,u),rmse(f.v,v))/Math.SQRT2,pressureRMSE:rmse(f.pressure,p),divergenceMax:r.divergence.max,energyResidual:r.energy.residual});
}
const nx=8,h=2*Math.PI/nx,nu=.5,u=Array.from({length:nx*nx},(_,i)=>.1*Math.sin((Math.floor(i/nx)+.5)*h)),v=Array(nx*nx).fill(0),lambda=-4*Math.sin(h/2)**2/h**2,exact=u.map(x=>x*Math.exp(nu*lambda*.5));
for(const dt of [.0625,.03125,.015625,.0078125]){const w=new HydrosFluids({nx,u,v,viscosity:nu});w.step(.5,{maxDt:dt});temporal.push({dt,steps:w.report().steps,velocityRMSE:rmse(w.fields().u,exact)})}
for(const a of [spatial,translated,temporal])for(let i=1;i<a.length;i++){a[i].observedVelocityOrder=Math.log2(a[i-1].velocityRMSE/a[i].velocityRMSE);if(a[i].pressureRMSE!==undefined)a[i].observedPressureOrder=Math.log2(a[i-1].pressureRMSE/a[i].pressureRMSE)}
const w=new HydrosFluids({nx:32,viscosity:.005,...(({u,v})=>({u,v}))(taylorGreen(32))});let maxDiv=0,maxResidual=0;for(let i=0;i<100;i++){const r=w.step(.1).report;maxDiv=Math.max(maxDiv,r.divergence.max);maxResidual=Math.max(maxResidual,Math.abs(r.energy.residual))}const endurance={...w.report(),maxDiv,maxResidual};
const result={runtime:process.version,platform:process.platform,arch:process.arch,cpu:cpus()[0]?.model,spatial,translated,temporal,endurance};const dir=process.argv[2]??'results/fluids';mkdirSync(dir,{recursive:true});writeFileSync(`${dir}/benchmark.json`,JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result,null,2));
