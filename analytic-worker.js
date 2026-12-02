import {createAnalyticProtocol} from './analytic-protocol.js';
const handle=createAnalyticProtocol();self.onmessage=e=>self.postMessage(handle(e.data));
