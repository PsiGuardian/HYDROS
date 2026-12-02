import {encodeHydros,decodeHydros} from './integration.js';
/** Serialized, transport-neutral client. Uncertain replies lock the client; reconnect and query receipts. */
export class HydrosClient {
 #transport;#queue=Promise.resolve();#uncertain=false;#seq=0;#prefix;
 constructor(transport,{prefix='hydros-client'}={}){if(typeof transport!=='function'||typeof prefix!=='string'||!/^[A-Za-z0-9][A-Za-z0-9_.:@-]{0,60}$/.test(prefix))throw Error('invalid client transport/prefix');this.#transport=transport;this.#prefix=prefix}
 get uncertain(){return this.#uncertain}
 request(command,args={},id=`${this.#prefix}-${++this.#seq}`){let request;try{request=decodeHydros(encodeHydros({version:1,id,command,args}))}catch(e){return Promise.reject(e)}const run=async()=>{if(this.#uncertain)throw Error('uncertain transport; reconnect and check receipt');let r;try{r=decodeHydros(encodeHydros(await this.#transport(request)));if(r.version!==1||r.id!==id||typeof r.ok!=='boolean'||(r.ok?!Object.hasOwn(r,'value'):typeof r.error!=='string'))throw Error('invalid transport response')}catch(e){this.#uncertain=true;throw e}if(!r.ok)throw Error(r.error);return r.value};const p=this.#queue.then(run);this.#queue=p.catch(()=>{});return p}
 capabilities(){return this.request('capabilities')}
 transact(id,operations){return this.request('transact',{operations},id)}
 read(session,command,args={}){return this.request('read',{session,command,args})}
 invoke(command,args={}){return this.request('invoke',{command,args})}
 receipt(transactionId){return this.request('receipt',{transactionId})}
 checkpoint(){return this.request('checkpoint')}
 restore(checkpoint){return this.request('restore',{checkpoint})}
}
/** One in-flight request per transport; explicit teardown or timeout locks the client via rejection. */
export function workerTransport(worker,{timeoutMs=30000}={}){if(!worker||typeof worker.postMessage!=='function'||!Number.isFinite(timeoutMs)||timeoutMs<=0)throw Error('invalid worker transport');let pending=null,closed=false;const settle=(error,value)=>{if(!pending)return;const p=pending;pending=null;clearTimeout(p.timer);error?p.reject(error):p.resolve(value)};const message=e=>settle(null,e.data);const nodeMessage=v=>settle(null,v);const error=e=>{closed=true;settle(e instanceof Error?e:Error('worker failure'))};const exit=()=>error(Error('worker exited'));if(typeof worker.addEventListener==='function'){worker.addEventListener('message',message);worker.addEventListener('error',error);worker.addEventListener('messageerror',error)}else{worker.on('message',nodeMessage);worker.on('error',error);worker.on('messageerror',error);worker.on('exit',exit)}const send=q=>new Promise((resolve,reject)=>{if(closed||pending)return reject(Error('worker transport closed or busy'));pending={resolve,reject,timer:setTimeout(()=>{closed=true;settle(Error('worker timeout'))},timeoutMs)};try{worker.postMessage(q)}catch(e){closed=true;settle(e)}});send.close=()=>{closed=true;settle(Error('worker transport closed'));if(typeof worker.removeEventListener==='function'){worker.removeEventListener('message',message);worker.removeEventListener('error',error);worker.removeEventListener('messageerror',error)}else{worker.off('message',nodeMessage);worker.off('error',error);worker.off('messageerror',error);worker.off('exit',exit)}};return send}
