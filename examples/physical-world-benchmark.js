import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {HydrosMaterials,physicalWorldPort as p} from '../index.js';
const r=new HydrosMaterials();r.registerSubstance({id:'s',revision:1,properties:{density:{value:1000,status:'estimated',source:'benchmark'}},provenance:{kind:'fixture',source:'benchmark'}});
const z=[0,0,0],q=[1,0,0,0];
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const n of [16,64,256]){
 const bodies=Array.from({length:n},(_,i)=>({id:'b'+i,velocityMps:z,angularMomentum:z,orientation:q,shape:{kind:'box',halfM:[.05,.05,.05]},friction:0,restitution:0}));
 const slots=bodies.map((b,i)=>({id:b.id,kind:'bulk',positionM:[i*.3,0,0],areaM2:1,capacityM3:1,porosity:0,grams:[[1000,0,0]]}));
 const state=p.create({matter:{registry:r.snapshot(),materials:[{ref:{id:'s',revision:1},latentUJPerG:null}],slots,actors:[],heatUJ:0,gravityMps2:0,handlingUJPerG:0,excavationUJPerG:0,compactionPa:0},bodies,supports:[]});
 const command={id:'a',kind:'advance',expectedRevision:0,durationS:.1,substeps:10,iterations:16};
 const measure=adaptive=>{for(let k=0;k<2;k++)p.step(state,{...command,adaptive});let result,start=performance.now(),cpu=process.cpuUsage();for(let i=0;i<5;i++)result=p.step(state,{...command,adaptive});const c=process.cpuUsage(cpu);return {meanElapsedMs:(performance.now()-start)/5,meanCpuMs:(c.user+c.system)/5000,work:result.receipt.result.work,rssBytes:process.memoryUsage().rss,state:result.state.mechanics};};
 const a=measure(true),b=measure(false),equal=JSON.stringify(a.state)===JSON.stringify(b.state);if(!equal)throw Error('differential mismatch');
 delete a.state;delete b.state;console.log(JSON.stringify({n,adaptive:a,numeric:b,equal}));
}
