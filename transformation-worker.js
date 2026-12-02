import {createTransformationProtocol} from './transformation-protocol.js';
const handle=createTransformationProtocol();
if(typeof self!=='undefined'&&typeof self.postMessage==='function'){self.onmessage=e=>self.postMessage(handle(e.data));}else{const {parentPort}=await import('node:worker_threads');if(parentPort)parentPort.on('message',m=>parentPort.postMessage(handle(m)));}
