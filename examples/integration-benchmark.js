import {performance} from 'node:perf_hooks';import {writeFileSync,mkdirSync,readdirSync,readFileSync,existsSync} from 'node:fs';import {resolve} from 'node:path';import {pathToFileURL} from 'node:url';import assert from 'node:assert/strict';
import {HydrosSession,HydrosStructure,HydrosTransformation,HydrosClient,createHydrosProtocol} from '../index.js';import {fixture,command} from './transformation-fixture.js';import {scenario} from './multiphysics-scenarios.js';
const previous=resolve(process.argv[2]??'../HYDROS-Physics-Framework-0.9.0'),historical=existsSync(resolve(previous,'index.js'));if(process.argv[2]&&!historical)throw Error('reference directory not found');const old=historical?await import(pathToFileURL(resolve(previous,'index.js')).href):await import('../index.js');assert.equal(old.HYDROS_VERSION,historical?'0.9.0':'1.0.1');
const out=process.argv[3]??'results/integration';mkdirSync(out,{recursive:true});
const open=(session,port,args={})=>({kind:'open',session,port,args}),call=(session,command,args={})=>({kind:'call',session,command,args});
const config={nodes:[{position:[0,0,0],mass:1,fixed:true},{position:[1,0,0],mass:1,displacement:[.01,0,0]}],bars:[{a:0,b:1,young:100,area:1}]};
const w=new HydrosSession(),terrain=[{materials:3}],state=scenario(),structure=new HydrosStructure(config).snapshot(),registry=fixture();
const specs=[['matter',{terrain},null],['mechanics',{config},old.createMechanicsProtocol],['fluids',{config:{nx:8}},old.createFluidsProtocol],['thermos',{config:{nx:8}},old.createThermosProtocol],['materials',{},old.createMaterialsProtocol],['structure',{config},old.createStructureProtocol],['compiler',{snapshot:structure},old.createCompilerProtocol],['transformation',{config:registry},old.createTransformationProtocol],['multiphysics',{config:state},old.createMultiphysicsProtocol]];
const direct=new Map();const m=new old.HydrosMatter(terrain);for(const [p,a,f] of specs){w.transact('open-'+p,[open(p,p,a)]);if(f){const h=f();const r=h({id:'i',version:1,command:'init',args:a});assert.ok(r.ok,r.error);direct.set(p,h)}}
const read=(p,cmd,a={})=>{const r=direct.get(p)({id:'r',version:1,command:cmd,args:a});assert.ok(r.ok,r.error);return r.value};
let comparisons=0;const counts={};const eq=(p,a,b)=>{assert.deepEqual(a,b);comparisons++;counts[p]=(counts[p]??0)+1};
for(let i=0;i<8;i++){
 const design={a:0,b:1,fraction:50,porosity:.2,aspect:1,orientation:'parallel'};const recipe=command('transfer-'+i,'transfer',['block'],{recipient:i%2?'alice':'bob'},i%2?'bob':'alice');
 const actions=[['matter','experiment',{cell:0,design}],['mechanics','step',{duration:.005}],['fluids','step',{duration:.005}],['thermos','step',{duration:.005}],['materials','registerSubstance',{descriptor:{id:'s'+i,revision:1,properties:{},provenance:{kind:'fixture',source:'compatibility'}}}],['structure','advance',{duration:.005}],['compiler','advance',{duration:.005}],['transformation','commit',{command:recipe}],['multiphysics','step',{duration:.005}]];
 const result=w.transact('batch-'+i,actions.map(([p,c,a])=>call(p,c,a)));
 actions.forEach(([p,c,a],j)=>{if(p==='matter'){eq(p,result.results[j],m.experiment(a.cell,a.design));eq(p,w.read(p,'snapshot'),{terrain,snapshot:m.snapshot()})}else{eq(p,result.results[j],read(p,c,a));eq(p,w.read(p,'snapshot'),read(p,'snapshot'))}});
}
const cp=w.checkpoint(),restored=HydrosSession.restore(JSON.parse(JSON.stringify(cp)));for(const [p] of specs)eq(p,restored.read(p,'snapshot'),w.read(p,'snapshot'));
// Runtime code modules (top-level .js), excluding index and newly added integration files.
const identical=(historical?readdirSync(previous):[]).filter(n=>n.endsWith('.js')&&!['index.js','transformation.js','transformation-protocol.js','structure-compiler.js','compiler-protocol.js'].includes(n));for(const n of identical)assert.ok(readFileSync(resolve(previous,n)).equals(readFileSync(new URL('../'+n,import.meta.url))),n);
// Synthetic inventory transfers: measure direct and coordinated paths with the same operations/receipts.
const samples=[],median=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)];const n=100;
for(let rep=0;rep<5;rep++){
 const a=new HydrosTransformation(fixture()),b=new HydrosSession(),batch=new HydrosSession();b.transact('seed',[open('inventory','transformation',{config:fixture()})]);batch.transact('seed',[open('inventory','transformation',{config:fixture()})]);const ops=Array.from({length:n},(_,i)=>command('t'+i,'transfer',['block'],{recipient:i%2?'alice':'bob'},i%2?'bob':'alice'));
 let t=performance.now();const expected=ops.map(op=>a.commit(op));const directMs=performance.now()-t;
 t=performance.now();const actual=ops.map((op,i)=>b.transact('batch-'+i,[call('inventory','commit',{command:op})]).results[0]);const transactionMs=performance.now()-t;assert.deepEqual(actual,expected);assert.deepEqual(b.read('inventory','snapshot'),a.snapshot());
 t=performance.now();const batched=[];for(let i=0;i<n;i+=10)batched.push(...batch.transact('batch-'+i,ops.slice(i,i+10).map(op=>call('inventory','commit',{command:op}))).results);const batchedMs=performance.now()-t;assert.deepEqual(batched,expected);assert.deepEqual(batch.read('inventory','snapshot'),a.snapshot());
 t=performance.now();const checkpoint=b.checkpoint();const checkpointMs=performance.now()-t;t=performance.now();const r=HydrosSession.restore(checkpoint);const replayMs=performance.now()-t;assert.deepEqual(r.checkpoint(),checkpoint);
 t=performance.now();ops.forEach((op,i)=>assert.deepEqual(b.transact('batch-'+i,[call('inventory','commit',{command:op})]).results[0],expected[i]));const retryMs=performance.now()-t;samples.push({directMs,transactionMs,batchedMs,checkpointMs,replayMs,retryMs,checkpointBytes:Buffer.byteLength(JSON.stringify(checkpoint))})
}
const medians=Object.fromEntries(Object.keys(samples[0]).map(k=>[k,median(samples.map(s=>s[k]))]));
const client=new HydrosClient(createHydrosProtocol());assert.equal((await client.capabilities()).engineVersion,'1.0.1');
const result={node:process.version,compatibility:{referenceVersion:old.HYDROS_VERSION,comparisons,counts,identicalModules:identical,ports:specs.length},benchmark:{operationsPerRun:n,repeats:samples.length,medians,samples},limitations:'Local trusted sessions; inventory and compiler fork validated private state; other ports restore touched snapshots; full replay cost grows with journal; no durable transaction or cross-domain physical ownership.'};writeFileSync(`${out}/benchmark.json`,JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result,null,2));
