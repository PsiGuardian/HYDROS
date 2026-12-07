import test from 'node:test';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {createMomentFluxPlan as plan} from '../fluids-fluxus.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
const check=(x,msg='assertion')=>{if(!x)throw Error(msg);};
const near=(a,b)=>check(Math.abs(a-b)<=1e-10*Math.max(1,Math.abs(a),Math.abs(b)),a+' != '+b);
const throws=f=>{let ok=false;try{f();}catch(e){ok=e instanceof RangeError;}check(ok,'RangeError expected');};
const mass=(m,v=[0,0,0])=>M.fromUniform(1,m,v);
const face=(a,b,areaM2=1,multiplicity=1)=>({a,b,areaM2,multiplicity,distanceM:1,mobilityKgPerMPaS:1});
const config=(states,volumesM3,interfaces)=>({states,volumesM3,interfaces,pressureSlopePaM3PerKg:1});
const pairs=[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]];
const raw=m=>{if(m===null)return Array(10).fill(0);const r=m.report(),v=r.meanVelocityMps;return [r.massKg,...r.momentumKgMps,...pairs.map(([i,j],k)=>r.dispersionKgM2ps2[k]+r.massKg*v[i]*v[j])];};
const totals=states=>states.reduce((a,m)=>raw(m).map((v,i)=>v+a[i]),Array(10).fill(0));
const compare=(a,b)=>a.forEach((v,i)=>near(v,b[i]));
test('AEQUILIBRIUM: equal density in different volumes sleeps without erasing agitation',()=>{
 const a=M.fromSamples([3,0,0,-3,0,0],1),b=mass(4,[2,0,0]);
 const s=new R(config([a,b],[1,2],[face(0,1)]));
 check(s.inspect().activeInterfaces===0);check(s.step(.1).examinedInterfaces===0);check(s.sampleCell(0).moments===a);check(s.sampleCell(1).moments===b);near(a.report().unresolvedKineticJ,9);
});
test('AEQUILIBRIUM: two equal volumes reach exact balance and reverse after external edit',()=>{
 const s=new R(config([mass(2),null],[1,1],[face(0,1)]));near(s.inspect().maxStepS,1);
 s.step(.5);near(s.sampleCell(0).pressurePa,1);near(s.sampleCell(1).pressurePa,1);check(s.inspect().activeInterfaces===0);
 s.setCell(1,mass(3));check(s.inspect().activeInterfaces===1);s.step(.5);near(s.sampleCell(0).pressurePa,2);near(s.sampleCell(1).pressurePa,2);check(s.inspect().activeInterfaces===0);
});
test('AEQUILIBRIUM: coarse/fine volumes and grouped conductance match explicit mass formula',()=>{
 const states=[mass(8,[1,2,3]),...Array.from({length:4},()=>mass(1,[-1,0,0]))];
 const s=new R(config(states,[2,1,1,1,1],[...Array.from({length:4},(_,i)=>face(0,i+1,.25,2)),face(1,0,.5)]));
 const before=totals(states);near(s.inspect().maxStepS,.8);s.step(.1);
 near(s.sampleCell(0).moments.massKg,7.25);near(s.sampleCell(1).moments.massKg,1.3);
 for(let i=2;i<5;i++)near(s.sampleCell(i).moments.massKg,1.15);
 compare(totals(s.snapshot()),before);
});
test('AEQUILIBRIUM: local cache matches full interface scan, including wake and closure',()=>{
 const n=32,states=Array.from({length:n},()=>mass(1)),faces=Array.from({length:n-1},(_,i)=>face(i,i+1));
 const cfg=config(states,Array(n).fill(1),faces),a=new R(cfg),b=new R({...cfg,localReduction:false});
 for(const s of [a,b])s.setCell(10,M.fromSamples([4,0,0,-2,0,0],1));
 const before=totals(a.snapshot());
 for(let i=0;i<8;i++){const x=a.step(.125),y=b.step(.125);check(x.examinedInterfaces<y.examinedInterfaces);a.snapshot().forEach((m,j)=>check(JSON.stringify(raw(m))===JSON.stringify(raw(b.sampleCell(j).moments))));}
 compare(totals(a.snapshot()),before);check(a.sampleCell(18).pressurePa>1);
});
test('AEQUILIBRIUM: monotone mass diffusion matches independent fine reference on irregular volumes',()=>{
 const volumes=[1,2,3,1],states=[mass(4),mass(1),null,mass(1)],faces=[face(0,1),face(1,2,.5),face(2,3,.25),face(3,0,.125)];
 const s=new R(config(states,volumes,faces));let a=states.map(m=>m?.massKg??0),dt=.1;
 for(let t=0;t<40;t++){const out=a.slice(),rho=a.map((m,i)=>m/volumes[i]);for(const f of faces){const d=dt*f.areaM2*(rho[f.a]-rho[f.b]);out[f.a]-=d;out[f.b]+=d;}a=out;s.step(dt);a.forEach((m,i)=>near(m,s.sampleCell(i).moments?.massKg??0));const next=a.map((m,i)=>m/volumes[i]);check(Math.max(...next)<=Math.max(...rho)+1e-12);check(Math.min(...next)>=Math.min(...rho)-1e-12);}
});
test('AEQUILIBRIUM: invalid steps and precision rejection are atomic',()=>{
 const s=new R(config([mass(2),mass(1)],[1,1],[face(0,1)]));const before=s.snapshot(),active=s.inspect().activeInterfaces;
 throws(()=>s.step(2));throws(()=>s.step(1e-30));throws(()=>s.setCell(0,{}));throws(()=>s.setCell(2,null));check(s.snapshot().every((m,i)=>m===before[i]));check(s.inspect().activeInterfaces===active);
 throws(()=>new R(config([mass(1),mass(1)],[1,0],[face(0,1)])));throws(()=>new R(config([mass(1),mass(1)],[1,1],[face(0,1,0)])));
});
test('FLUXUS: sparse reads only affected cells and returns equivalent patch',()=>{
 const a=[mass(3),null,mass(1)],p=plan(3,[{from:0,to:1,rateKgPerS:1}]),reads=[];
 const r=p.stepSparse(i=>{reads.push(i);return a[i];},1),{step}=p,b=step(a,1).states;
 check(reads.length===2&&!reads.includes(2));check(r.updates.size===2);for(const [i,m] of r.updates)compare(raw(m),raw(b[i]));check(a[2]===b[2]);check(a[0].massKg===3);
});
