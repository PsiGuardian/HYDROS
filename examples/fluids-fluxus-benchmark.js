import {HydrosVelocityMoments as M} from '../dispersio.js';
import {createMomentFluxPlan as plan} from '../fluids-fluxus.js';
const pairs=[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]];
const raw=m=>{const r=m.report(),v=r.meanVelocityMps;return [r.massKg,...r.momentumKgMps,...pairs.map(([i,j],k)=>r.dispersionKgM2ps2[k]+r.massKg*v[i]*v[j])];};
const initial=Array.from({length:4},(_,i)=>M.fromSamples([i,1,-1,-i,2,3],50));
const dt=.1,steps=300,trials=5,rate=.001;
function run(multiplicity,compact){
 const start=Date.now(),faces=[];
 for(let i=0;i<4;i++)if(compact)faces.push({from:i,to:(i+1)%4,rateKgPerS:rate,multiplicity});else for(let j=0;j<multiplicity;j++)faces.push({from:i,to:(i+1)%4,rateKgPerS:rate});
 let result;
 if(compact){const p=plan(4,faces);let a=initial;for(let t=0;t<steps;t++)a=p.step(a,dt).states;result=a.map(raw);}
 else {let a=initial.map(raw);for(let t=0;t<steps;t++){const out=a.map(v=>v.slice());for(const f of faces){const src=a[f.from],r=f.rateKgPerS*dt/src[0],x=out[f.from],y=out[f.to];for(let k=0;k<10;k++){const d=src[k]*r;x[k]-=d;y[k]+=d;}}a=out;}result=a;}
 return {ms:Date.now()-start,result};
}
const median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const rows=[];
for(const multiplicity of [64,512,2048]){
 run(multiplicity,false);run(multiplicity,true);
 const dense=[],compact=[];let maxError=0;
 for(let t=0;t<trials;t++){let a,b;if(t%2){b=run(multiplicity,true);a=run(multiplicity,false);}else{a=run(multiplicity,false);b=run(multiplicity,true);}dense.push(a.ms);compact.push(b.ms);
 for(let i=0;i<4;i++)for(let k=0;k<10;k++){const x=a.result[i][k],y=b.result[i][k],e=Math.abs(x-y)/Math.max(1,Math.abs(x),Math.abs(y));maxError=Math.max(e,maxError);if(e>1e-8)throw Error('moment mismatch '+e);}}
 rows.push({representedFaces:4*multiplicity,groupedInterfaces:4,denseMs:median(dense),compactMs:median(compact),denseTrialsMs:dense,compactTrialsMs:compact,maxError});
}
console.log(JSON.stringify({steps,trials,clock:'Date.now wall milliseconds',rows},null,2));
