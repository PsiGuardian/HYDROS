import {performance} from 'node:perf_hooks';
import {contactWorldPort as p} from '../index.js';
const body=(i)=>({id:String(i),positionM:[i%64*2,Math.floor(i/64)*2,0],massKg:1,fixed:false,velocityMps:[0,0,0],angularRadps:[0,0,0],shape:{kind:'sphere',radiusM:.4},friction:.5,restitution:0});
console.log(JSON.stringify({node:process.version,platform:process.platform,arch:process.arch}));
for(const n of [128,512,2048,4096]){
 const bodies=Array.from({length:n},(_,i)=>body(i));for(let i=0;i<3;i++)p.candidates(bodies);
 const start=performance.now();let out;for(let i=0;i<10;i++)out=p.candidates(bodies);
 console.log(JSON.stringify({n,meanMs:(performance.now()-start)/10,checks:out.checks,pairs:out.pairs.length,allPairs:n*(n-1)/2,rssBytes:process.memoryUsage().rss}));
}
