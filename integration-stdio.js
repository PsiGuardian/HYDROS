// Local trusted subprocess transport. No network service, authentication or durable storage.
import {createInterface} from 'node:readline';
import {createHydrosProtocol,decodeHydros,encodeHydros} from './integration.js';
const handle=createHydrosProtocol();
const lines=createInterface({input:process.stdin,crlfDelay:Infinity,terminal:false});
for await(const line of lines){let response;try{response=handle(decodeHydros(line))}catch(e){response={version:1,id:null,ok:false,error:String(e.message??e)}}process.stdout.write(encodeHydros(response)+'\n')}
