import {createThermosProtocol} from './thermos-protocol.js';
const handle=createThermosProtocol();self.onmessage=({data})=>self.postMessage(handle(data));
