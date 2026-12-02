import {createMultiphysicsProtocol} from './multiphysics-protocol.js';
const handle=createMultiphysicsProtocol();self.onmessage=({data})=>self.postMessage(handle(data));
