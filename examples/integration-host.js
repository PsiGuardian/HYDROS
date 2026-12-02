// A fixture of an EXTERNAL orchestrator. It does not import ZETA, MORPHOS or ARKHÉ.
import {HydrosClient,createHydrosProtocol} from '../index.js';
import {fixture,command} from './transformation-fixture.js';
import assert from 'node:assert/strict';
const client=new HydrosClient(createHydrosProtocol(),{prefix:'host'});
await client.transact('world-init',[{kind:'open',session:'inventory',port:'transformation',args:{config:fixture()}}]);
// A proposal authored by the fixture host, not a discovery by a real ZETA agent.
const candidate=command('cut-27','cut',['block'],{outputIds:['fragment-a','fragment-b'],axis:0,atMm:60});
const proposal=await client.read('inventory','preview',{command:candidate});
assert.equal(proposal.inventoryCommitted,false);
const transaction=await client.transact('fabrication-27',[{kind:'call',session:'inventory',command:'commit',args:{command:candidate}}]);
const receipt=transaction.results[0];
// Publication is downstream of commit, never a request to create more matter.
const visualDelta={transactionId:transaction.transactionId,operationId:receipt.operationId,retiredIds:receipt.inputs.filter(i=>!receipt.outputs.some(o=>o.id===i.id)).map(i=>i.id),confirmedInventory:receipt.outputs.map(o=>({instanceId:o.id,owner:o.owner,parts:o.parts.map(p=>({physicalRef:p.ref,massG:p.massG,sizeM:p.shape?.sizeMm.map(n=>n/1000)??null,waste:p.waste})),mechanicalBondValidated:false})),physicalModel:receipt.physicalModel};
// A renderer failure could re-read this receipt, not call fabrication again.
assert.deepEqual(await client.receipt('fabrication-27'),transaction);
const audit=await client.invoke('validation.inventory',{snapshot:await client.read('inventory','snapshot')});assert.equal(audit.pass,true);
console.log(JSON.stringify({proposal,visualDelta,audit,checkpointFormat:(await client.checkpoint()).format},null,2));
