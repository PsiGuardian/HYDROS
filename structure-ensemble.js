import {HydrosStructure} from './structure.js';
/** Exact sharing of independent local-frame simulation states. Not an inventory, no inter-instance contact. */
export class StructureEnsemble {
 #instances=new Map();
 #limit=4096;
 #checkId(id){if(typeof id!=='string'||id.length<1||id.length>128)throw new RangeError('invalid instance id')}
 #fresh(id){this.#checkId(id);if(this.#instances.has(id)||this.#instances.size>=this.#limit)throw new RangeError('duplicate id or capacity')}
 #get(id){this.#checkId(id);const s=this.#instances.get(id);if(!s)throw new RangeError('unknown instance');return s}
 create(id,config){this.#fresh(id);const s=new HydrosStructure(config);this.#instances.set(id,s)}
 fork(id,sourceId){this.#fresh(id);const s=this.#get(sourceId);this.#instances.set(id,s)}
 remove(id){this.#get(id);this.#instances.delete(id)}
 setLoad(id,node,force){const next=HydrosStructure.restore(this.#get(id).snapshot());const r=next.setLoad(node,force);this.#instances.set(id,next);return r}
 advanceAll(duration,options={}){
  if(!this.#instances.size)throw new RangeError('empty ensemble');
  const next=new Map();
  // Commit only when every distinct branch succeeds. No speculative state is exposed.
  for(const s of new Set(this.#instances.values())){const w=HydrosStructure.restore(s.snapshot());w.advance(duration,options);next.set(s,w)}
  this.#instances=new Map([...this.#instances].map(([id,s])=>[id,next.get(s)]));
  return this.summary();
 }
 report(id){return this.#get(id).report()}
 instanceSnapshot(id){return this.#get(id).snapshot()}
 summary(){return {instances:this.#instances.size,distinctStates:new Set(this.#instances.values()).size}}
}
