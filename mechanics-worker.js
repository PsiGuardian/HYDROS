import {createMechanicsProtocol} from './mechanics-protocol.js';
const handle=createMechanicsProtocol();
self.onmessage=({data})=>self.postMessage(handle(data));
