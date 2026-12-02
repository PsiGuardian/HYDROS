/** HYDROS unified session API v1. Explicit authority boundaries; no implicit coupling. */
import {HydrosMatter} from './ledger.js';
import {evaluateDesign,designInputs,probeFluid} from './matter.js';
import {createMechanicsProtocol} from './mechanics-protocol.js';
import {createFluidsProtocol} from './fluids-protocol.js';
import {createThermosProtocol} from './thermos-protocol.js';
import {createMaterialsProtocol} from './materials-protocol.js';
import {createStructureProtocol} from './structure-protocol.js';
import {createCompilerProtocol} from './compiler-protocol.js';
import {createTransformationProtocol} from './transformation-protocol.js';
import {createMultiphysicsProtocol} from './multiphysics-protocol.js';
import {advanceThermoFluid,advanceThermoMechanics} from './thermos-coupling.js';
import {inspectAnalytic,advanceAnalytic} from './structure-analytic.js';
import {inspectMultiscale,advanceMultiscale} from './structure-multiscale.js';
import {compileUniformDrag,restoreUniformDrag} from './multiphysics-analytic.js';
import {thermoelasticCell} from './multiphysics.js';
import {auditMatter,auditMechanics,auditInventory,auditMultiphysics,auditClosedInterval} from './validation.js';
export const HYDROS_SESSION_VERSION=1;
export const SESSION_LIMITS=Object.freeze({sessions:64,operations:16,transactions:2048,entries:1000000,depth:64,chars:32*1024*1024});
const L=SESSION_LIMITS,require=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS session: '+msg)};
const own=(o,k)=>Object.hasOwn(o,k),plain=x=>x!==null&&typeof x==='object'&&(Object.getPrototypeOf(x)===Object.prototype||Object.getPrototypeOf(x)===null);
// Strict JSON with preservation of signed zero, no coercion of nonfinite values, holes or accessors.
// This encoder is also the wire format for checkpoints and exact retries. Object key order is retained.
function measure(value){let count=0,length=0,maxDepth=0;const path=new Set();const emit=s=>{length+=s.length;require(length<=L.chars,'JSON size');return s};function visit(x,d){maxDepth=Math.max(maxDepth,d);require(++count<=L.entries&&d<=L.depth,'JSON complexity');if(x===null||typeof x==='boolean')return emit(String(x));if(typeof x==='string')return emit(JSON.stringify(x));if(typeof x==='number'){require(Number.isFinite(x),'nonfinite number');return emit(Object.is(x,-0)?'-0':String(x))}require(typeof x==='object'&&(Array.isArray(x)||plain(x))&&!path.has(x),'non-JSON or cyclic value');path.add(x);let out;if(Array.isArray(x)){require(x.length<=L.entries&&Reflect.ownKeys(x).length===x.length+1,'sparse or extended array');const a=[];for(let i=0;i<x.length;i++){const p=Object.getOwnPropertyDescriptor(x,String(i));require(p&&own(p,'value'),'array accessor');a.push(visit(p.value,d+1))}emit('[');emit(']');length+=Math.max(0,a.length-1);out='['+a.join(',')+']'}else{const a=[];for(const k of Reflect.ownKeys(x)){require(typeof k==='string'&&!['__proto__','constructor','prototype'].includes(k),'unsafe object key');const p=Object.getOwnPropertyDescriptor(x,k);require(p.enumerable&&own(p,'value'),'object accessor or hidden property');a.push(emit(JSON.stringify(k))+emit(':')+visit(p.value,d+1))}emit('{');emit('}');length+=Math.max(0,a.length-1);out='{'+a.join(',')+'}'}path.delete(x);require(length<=L.chars,'JSON size');return out}const text=visit(value,0);return {text,entries:count,chars:length,maxDepth}}
export function encodeHydros(value){return measure(value).text}
export function decodeHydros(text){require(typeof text==='string'&&text.length<=L.chars,'JSON text');const x=JSON.parse(text);encodeHydros(x);return x}
const copy=x=>JSON.parse(encodeHydros(x));
function shape(x,allowed,required=[]){require(plain(x)&&Object.keys(x).every(k=>allowed.includes(k))&&required.every(k=>own(x,k)),'invalid fields');return x}
function identifier(x){require(typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:@-]{0,95}$/.test(x),'identifier');return x}
// Argument contracts: question mark denotes optional field. Port-level validators check physical values.
function args(x,spec=''){const fields=spec?spec.split(' '):[];return shape(x,fields.map(k=>k.replace(/\?$/,'')),fields.filter(k=>!k.endsWith('?')))}
function matterProtocol(){let world,terrain;return ({id,command,args:a})=>{try{let value;if(command==='init'||command==='restore'){require(Array.isArray(a.terrain)&&a.terrain.length<=4096,'matter terrain size');const t=copy(a.terrain),w=command==='init'?new HydrosMatter(t):HydrosMatter.restore(t,a.snapshot);value=w.report();terrain=t;world=w}else{require(world,'not initialized');switch(command){case 'snapshot':value={terrain:copy(terrain),snapshot:world.snapshot()};break;case 'experiment':value=world.experiment(a.cell,a.design);break;case 'setFluid':world.setFluid(a.cell,a.fluid);value=world.cellReport(a.cell);break;case 'cellReport':case 'availableMaterials':value=world[command](a.cell);break;case 'report':case 'assert':value=world[command]();break;default:throw Error('unknown matter command')}}return {id,ok:true,value}}catch(e){return {id,ok:false,error:String(e.message??e)}}}}
const port=(factory,init,restore,mutations,reads,save='snapshot',restoreKey='snapshot')=>({factory,init,restore,mutations,reads,save,restoreKey});
const ports=Object.freeze({
 matter:port(matterProtocol,'terrain','terrain snapshot',{experiment:'cell design',setFluid:'cell fluid'},{cellReport:'cell',availableMaterials:'cell',report:'',snapshot:'',assert:''}),
 mechanics:port(createMechanicsProtocol,'config','snapshot',{step:'duration options?',setLoad:'node force'},{report:'',snapshot:'',assert:''}),
 fluids:port(createFluidsProtocol,'config?','snapshot',{step:'duration options?',setAcceleration:'acceleration'},{report:'',fields:'',sampleMatter:'x y temperature',snapshot:'',assert:''}),
 thermos:port(createThermosProtocol,'config?','snapshot',{step:'duration options?',setPower:'power',setBoundaryFlux:'flux',setVelocity:'u v'},{report:'',fields:'',sample:'x y',snapshot:'',assert:''}),
 materials:port(createMaterialsProtocol,'','snapshot',{registerSubstance:'descriptor',registerComposite:'descriptor',importReferences:''},{get:'ref',latest:'id',list:'',evaluate:'ref',planMass:'ref massG',bar:'ref geometry',thermal:'ref options?',snapshot:''}),
 structure:port(createStructureProtocol,'config','snapshot',{step:'duration options?',advance:'duration options?',setLoad:'node force'},{report:'',snapshot:'',assert:'',causalReport:''}),
 compiler:port(createCompilerProtocol,'snapshot options?','checkpoint',{advance:'duration',setLoad:'node force'},{sample:'node',inspect:'',snapshot:'',checkpoint:'',report:'',assert:''},'checkpoint','checkpoint'),
 transformation:port(createTransformationProtocol,'config','snapshot',{commit:'command'},{preview:'command',receipt:'operationId',get:'itemId',list:'owner?',report:'',assert:'',snapshot:''}),
 multiphysics:port(createMultiphysicsProtocol,'config','state',{step:'duration options?'},{report:'',snapshot:''},'snapshot','state')
});
const functions=Object.freeze({
 'matter.evaluate':['design',a=>evaluateDesign(a.design)],'matter.inputs':['design',a=>designInputs(a.design)],'matter.probe':['specimen fluid?',a=>probeFluid(a.specimen,a.fluid)],
 'analytic.inspect':['snapshot duration',a=>inspectAnalytic(a.snapshot,a.duration)],'analytic.advance':['snapshot duration options?',a=>advanceAnalytic(a.snapshot,a.duration,a.options)],
 'multiscale.inspect':['snapshot duration options?',a=>inspectMultiscale(a.snapshot,a.duration,a.options)],'multiscale.advance':['snapshot duration options?',a=>advanceMultiscale(a.snapshot,a.duration,a.options)],
 'thermos.fluid':['pair duration options?',a=>advanceThermoFluid(a.pair,a.duration,a.options)],'thermos.mechanics':['pair duration options?',a=>advanceThermoMechanics(a.pair,a.duration,a.options)],
 'multiphysics.thermoelastic':['config change',a=>thermoelasticCell(a.config,a.change)],'multiphysics.compileUniformDrag':['state horizon?',a=>compileUniformDrag(a.state,a.horizon).checkpoint()], 'multiphysics.sampleUniformDrag':['checkpoint time',a=>restoreUniformDrag(a.checkpoint).sample(a.time)],
 'validation.matter':['terrain snapshot',a=>auditMatter(a.terrain,a.snapshot)],'validation.mechanics':['snapshot options?',a=>auditMechanics(a.snapshot,a.options)],'validation.inventory':['snapshot',a=>auditInventory(a.snapshot)],'validation.multiphysics':['state options?',a=>auditMultiphysics(a.state,a.options)],'validation.closedInterval':['before after options?',a=>auditClosedInterval(a.before,a.after,a.options)]
});
const spec=p=>{require(typeof p==='string'&&own(ports,p),'unknown port');return ports[p]};
function run(entry,command,a){const r=entry.handle({id:'local',version:1,command,args:a});require(r?.ok===true,r?.error??'port failure');return copy(r.value)}
function saved(e){return run(e,spec(e.port).save,{})}
function newEntry(p,mode,a){const s=spec(p);args(a,s[mode]);const e={port:p,handle:s.factory()};const value=run(e,mode,a);return {entry:e,value}}
function fork(e){if(typeof e.handle.fork==='function')return {port:e.port,handle:e.handle.fork()};const state=JSON.parse(e.checkpointText);return newEntry(e.port,'restore',e.port==='matter'?state:{[spec(e.port).restoreKey]:state}).entry}
export function hydrosCapabilities(){return {apiVersion:1,engineVersion:'1.0.0',limits:{...L},ports:Object.fromEntries(Object.entries(ports).map(([k,p])=>[k,{version:1,init:p.init,import:p.restore,mutations:{...p.mutations},reads:{...p.reads},checkpoint:p.save}])),functions:Object.fromEntries(Object.entries(functions).map(([k,[a]])=>[k,a])),units:{length:'m (cut size mm)',time:'s',mass:'kg (inventory g)',energy:'J (inventory budget µJ)',temperature:'K'},authority:{coupling:'explicit',inventory:'closed per session',atomicity:'in-memory only',authentication:'host',geometry:'host proposals; no automatic physical bond',chemistry:false,automaticContacts:false}}}
/** Stateful coordinator. Reads and pure calls are not journaled; every successful transaction has a stable receipt. */
export class HydrosSession {
 #sessions=new Map();#receipts=new Map();#journal=[];#journalChars=0;#journalEntries=0;#stateChars=0;#stateEntries=0;#receiptChars=0;
 list(){return [...this.#sessions].map(([session,e])=>({session,port:e.port}))}
 #entry(id){identifier(id);const e=this.#sessions.get(id);require(e,'unknown session');return e}
 read(session,command,a={}){a=copy(a);const e=this.#entry(session),p=spec(e.port);require(typeof command==='string'&&own(p.reads,command),'not a read command');args(a,p.reads[command]);return run(e,command,a)}
 invoke(command,a={}){a=copy(a);require(typeof command==='string'&&own(functions,command),'unknown function');const [s,f]=functions[command];args(a,s);return copy(f(a))}
 receipt(id){identifier(id);const r=this.#receipts.get(id);return r?copy(r.value):null}
 transact(id,operations){identifier(id);const request=encodeHydros(operations);const ops=JSON.parse(request);require(Array.isArray(ops)&&ops.length>=1&&ops.length<=L.operations,'operation count');const prior=this.#receipts.get(id);if(prior){require(prior.request===request,'transaction id conflict');return copy(prior.value)}require(this.#journal.length<L.transactions&&this.#journalChars+request.length+id.length<=L.chars/2,'journal capacity');
  const staged=new Map(),values=[];let opens=0;for(const op of ops){shape(op,['kind','session','port','command','args'],['kind','session']);const sid=identifier(op.session),a=own(op,'args')?op.args:{};if(op.kind==='open'||op.kind==='import'){shape(op,['kind','session','port','args'],['kind','session','port']);require(!this.#sessions.has(sid)&&!staged.has(sid),'session already exists');require(this.#sessions.size+(++opens)<=L.sessions,'session capacity');const {entry,value}=newEntry(op.port,op.kind==='open'?'init':'restore',a);staged.set(sid,entry);values.push(value)}else if(op.kind==='call'){shape(op,['kind','session','command','args'],['kind','session','command']);let e=staged.get(sid)??this.#entry(sid);const p=spec(e.port);require(typeof op.command==='string'&&own(p.mutations,op.command),'not a mutation command');args(a,p.mutations[op.command]);if(!staged.has(sid)){e=fork(e);staged.set(sid,e)}const value=run(e,op.command,a); // MATTER exhaustion is a physical refusal, not a successful batch.
    require(!(e.port==='matter'&&op.command==='experiment'&&value.status!=='completed'),'matter experiment exhausted');values.push(value)}else throw new RangeError('HYDROS session: unknown operation kind')}
  // Preflight persistence and response limits before the atomic publish boundary.
  const value={transactionId:id,results:values},r=measure(value),j=measure({id,operations:ops});
  // Extra headroom accounts for wrapper fields, separators and escaped checkpoint payload.
  require(this.#receiptChars+r.chars<=L.chars&&j.maxDepth<=L.depth-2,'receipt or journal capacity');
  let stateChars=this.#stateChars,stateEntries=this.#stateEntries;
  for(const [sid,e] of staged){const old=this.#sessions.get(sid);if(old){stateChars-=old.stateChars;stateEntries-=old.stateEntries}const state=saved(e),m=measure({session:sid,port:e.port,state});require(m.maxDepth<=L.depth-2,'checkpoint depth');e.checkpointText=encodeHydros(state);e.stateChars=m.chars+1;e.stateEntries=m.entries;stateChars+=e.stateChars;stateEntries+=e.stateEntries}
  require(stateChars+this.#journalChars+j.chars+this.#journal.length+128<=L.chars/4&&stateEntries+this.#journalEntries+j.entries+32<=L.entries,'checkpoint capacity');
  // Even the complete wire response must fit before a mutation is published.
  encodeHydros({version:1,id,ok:true,value});
  const stored=JSON.parse(r.text);for(const [sid,e] of staged)this.#sessions.set(sid,e);this.#receipts.set(id,{request,value:stored});this.#journal.push({id,operations:ops});this.#journalChars+=j.chars;this.#journalEntries+=j.entries;this.#stateChars=stateChars;this.#stateEntries=stateEntries;this.#receiptChars+=r.chars;return value;
 }
 checkpoint(){const data={schemaVersion:1,engineVersion:'1.0.0',journal:this.#journal,states:[...this.#sessions].map(([session,e])=>({session,port:e.port,state:JSON.parse(e.checkpointText)}))};return {format:'hydros-session-v1',payload:encodeHydros(data)}}
 static restore(checkpoint){shape(checkpoint,['format','payload'],['format','payload']);require(checkpoint.format==='hydros-session-v1','checkpoint format');const d=decodeHydros(checkpoint.payload);shape(d,['schemaVersion','engineVersion','journal','states'],['schemaVersion','engineVersion','journal','states']);require(d.schemaVersion===1&&d.engineVersion==='1.0.0'&&Array.isArray(d.journal)&&d.journal.length<=L.transactions&&Array.isArray(d.states)&&d.states.length<=L.sessions,'checkpoint version or bounds');const w=new HydrosSession();for(const t of d.journal){shape(t,['id','operations'],['id','operations']);require(!w.#receipts.has(t.id),'duplicate journal id');w.transact(t.id,t.operations)}const actual=decodeHydros(w.checkpoint().payload);require(encodeHydros(actual.states)===encodeHydros(d.states),'checkpoint replay mismatch');return w}
}
export function createHydrosProtocol(){let world=new HydrosSession();return request=>{let id=null;try{const q=copy(request);shape(q,['version','id','command','args'],['version','id','command']);id=identifier(q.id);require(q.version===1,'API version');const a=own(q,'args')?q.args:{};let value;switch(q.command){case 'capabilities':args(a);value=hydrosCapabilities();break;case 'list':args(a);value=world.list();break;case 'read':args(a,'session command args?');value=world.read(a.session,a.command,a.args);break;case 'invoke':args(a,'command args?');value=world.invoke(a.command,a.args);break;case 'transact':args(a,'operations');value=world.transact(id,a.operations);break;case 'receipt':args(a,'transactionId');value=world.receipt(a.transactionId);break;case 'checkpoint':args(a);value=world.checkpoint();break;case 'restore':args(a,'checkpoint');require(world.list().length===0,'restore requires fresh protocol');world=HydrosSession.restore(a.checkpoint);value=world.list();break;default:throw Error('unknown session command')}const response={version:1,id,ok:true,value};if(q.command!=='transact')encodeHydros(response);return response}catch(e){return {version:1,id,ok:false,error:String(e.message??e)}}}}
