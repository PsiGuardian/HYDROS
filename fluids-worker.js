import {createFluidsProtocol} from './fluids-protocol.js';
const handle=createFluidsProtocol();self.onmessage=({data})=>self.postMessage(handle(data));
