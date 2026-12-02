import {createStructureProtocol} from './structure-protocol.js';
const handle=createStructureProtocol();
self.onmessage=e=>self.postMessage(handle(e.data));
