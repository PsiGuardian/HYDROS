import {spawnSync} from 'node:child_process';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {resolve} from 'node:path';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
const gc=()=>{global.gc();global.gc();global.gc();return process.memoryUsage().heapUsed;};
async function trial(mode,n,dense,base){
 const root=mode==='base'?pathToFileURL(resolve(base)+'/'):new URL('../',import.meta.url);
 const {HydrosPressureRelaxation:R}=await import(new URL('fluids-aequilibrium.js',root));
 const {HydrosVelocityMoments:M}=await import(new URL('dispersio.js',root));
 const {binary64Ticks:T}=await import(new URL('residuum.js',root));
 const states=Array.from({length:n},(_,i)=>M.fromUniform(1,dense?1+(i%3)*.125:i===n/2?2:1,[dense?i%3:0,0,0]));
 const cfg={states,volumesM3:Array.from({length:n},(_,i)=>dense?[1,3,7][i%3]:1),interfaces:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:dense?.3:1})),pressureSlopePaM3PerKg:dense?.4:1,residualTransport:true,compactResidualBases:true,exactResidualGradients:true,residualCarry:dense,...(mode==='compact'?{compactResidualStorage:true}:{})};
 const before=gc(),t0=process.cpuUsage(),s=new R(cfg),c0=process.cpuUsage(t0),idle=gc();let examined=0,transfers=0;
 const steps=dense?(n===1024?32:8):64,t1=process.cpuUsage();
 for(let t=0;t<steps;t++){const w=s.step(.125);examined+=w.examinedInterfaces;transfers+=w.groupedTransfers;}
 const c1=process.cpuUsage(t1),evolved=gc(),rss=process.resourceUsage().maxRSS;
 const hash=createHash('sha256');let float64=0,integers=0,integerBits=0,actual=0n;
 const initial=states.reduce((a,m)=>a+T(m.massKg),0n),expectedClasses=new Map(),actualClasses=new Map();
 for(const m of states){const k=m.report().meanVelocityMps[0];expectedClasses.set(k,(expectedClasses.get(k)??0n)+T(m.massKg));}
 for(const p of s.snapshot()){if(!p){hash.update('null');continue;}actual+=p.massTicks;const weights=[...p.weights()].map(([b,q])=>{const k=b.moments.report().meanVelocityMps[0];actualClasses.set(k,(actualClasses.get(k)??0n)+q);return [k,q.toString()];});hash.update(JSON.stringify(weights));
  if(p.storageReport){const r=p.storageReport();float64+=r.float64;integers+=r.integers;integerBits+=r.integerBits;}
  else{const q=[p.massTicks,...(p.basisCount>1?[...p.weights().values()]:[])];integers+=q.length;integerBits+=q.reduce((sum,x)=>sum+x.toString(2).length,0);}}
 for(const f of s.residualRequests())hash.update(`${f.a}:${f.b}:${f.numerator}/${f.denominator};`);
 assert.equal(actual,initial);assert.deepEqual(actualClasses,expectedClasses);
 return {mode,n,dense,steps,constructionCpuMs:(c0.user+c0.system)/1000,stepCpuMs:(c1.user+c1.system)/1000,idleHeapBytes:idle-before,evolvedHeapBytes:evolved-before,peakRSSKiB:rss,examined,transfers,float64,integers,integerBits,hash:hash.digest('hex')};
}
if(process.argv[2]==='--trial'){console.log(JSON.stringify(await trial(process.argv[3],+process.argv[4],process.argv[5]==='dense',process.argv[6])));}
else{
 const base=process.argv[2],sizes=process.argv[3]?[+process.argv[3]]:[1024,16384],repeats=+(process.argv[4]??3);if(!base)throw Error('usage: node examples/fluids-compactio-benchmark.js /path/to/ADAPTATIO [size] [repeats]');
 const med=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)],results=[];
 for(const n of sizes)for(const dense of [false,true]){
  const samples={base:[],compact:[]};for(let i=0;i<repeats;i++)for(const mode of (i%2?['compact','base']:['base','compact'])){
   const p=spawnSync(process.execPath,['--expose-gc',fileURLToPath(import.meta.url),'--trial',mode,String(n),dense?'dense':'sparse',resolve(base)],{encoding:'utf8'});if(p.status!==0)throw Error(p.stderr);samples[mode].push(JSON.parse(p.stdout));
  }
  for(const a of Object.values(samples).flat())assert.equal(a.hash,samples.base[0].hash);
  for(const [mode,arr] of Object.entries(samples)){const {hash,...row}=arr[0];for(const k of ['constructionCpuMs','stepCpuMs','idleHeapBytes','evolvedHeapBytes','peakRSSKiB'])row[k]=med(arr.map(x=>x[k]));results.push(row);}
 }
 console.log(JSON.stringify({repeats,results},null,2));
}
