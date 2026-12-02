import {createMultiscaleProtocol} from './multiscale-protocol.js';
const handle=createMultiscaleProtocol();self.onmessage=e=>self.postMessage(handle(e.data));
