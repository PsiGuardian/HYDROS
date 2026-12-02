import {createCompilerProtocol} from './compiler-protocol.js';
const handle=createCompilerProtocol();self.onmessage=e=>self.postMessage(handle(e.data));
