# HYDROS 1.0.0 — INTEGRATION / session API 1

Stable initial interface over the existing models. This release does not claim complete physics, certified structural safety, cryptographic history authentication, or the integration of actual game engines.

## Authority and units

- HYDROS owns physical models, declared material revisions, and the balances within each seeded inventory. ZETA owns proposals, decisions, learning; MORPHOS owns geometry and sprites; an external host owns orchestration, authentication, durable storage, mapping of physical identities and clock domains.
- Seconds, metres, kg, J and absolute K are used by numerical solvers. TRANSFORMATION explicitly uses whole grams, mm and integer microjoules of **work budget**, not automatically heat. Do not equate ticks or game energy with SI values.
- Opening/importing a session seeds an independent trusted model. The coordinator does not prove that two seeded worlds refer to different real matter. No automatic transfer between inventories, no automatic binding of an inventory item to a mechanical node, no global cross-model mass sum. Opening a second copy of a ledger is not permission to count it twice.

## API

`HydrosSession` is synchronous; `HydrosClient` serializes calls over a supplied transport. `createHydrosProtocol()` owns one isolated coordinator. Envelope: `{version:1,id:"stable-id",command,args:{...}}`; response `{version:1,id,ok:true,value}` or `{version:1,id,ok:false,error}`. Only `transact` uses the request ID as a mutation/idempotency key. A fresh client should use a distinct prefix for diagnostic request IDs; the host supplies transaction IDs explicitly. `restore` is allowed only on a fresh, empty protocol.

| command | args | semantics |
|---|---|---|
| `capabilities` | `{}` | Nine stateful ports, seventeen pure functions, schemas, limits, units |
| `list` | `{}` | Session names and port names |
| `transact` | `{operations:[...]}` | Atomic batch, receipt |
| `read` | `{session,command,args?}` | Detached observation; no physical consumption |
| `invoke` | `{command,args?}` | Stateless evaluation, candidate advancement, audits |
| `receipt` | `{transactionId}` | Original batch result or null |
| `checkpoint` | `{}` | Opaque JSON-safe replay checkpoint |
| `restore` | `{checkpoint}` | Replay into fresh coordinator only |

Use `hydrosCapabilities()` for precise argument keys. A `?` denotes an optional key. Legacy port versions remain 1. `matter`, `mechanics`, `fluids`, `thermos`, `materials`, `structure`, `compiler`, `transformation`, `multiphysics` have stateful sessions. ANALYTIC and MULTISCALE are stateless candidate evaluations; VALIDATION and the thermal pair functions are also stateless. The uniform-drag checkpoint/sample function recompiles on each stateless request; use `compileUniformDrag` directly for high-frequency random access.

### Open, import, mutate

```js
import {HydrosClient,createHydrosProtocol} from './index.js';
const client = new HydrosClient(createHydrosProtocol());
await client.transact('seed-1', [{kind:'open',session:'stock',port:'matter',args:{terrain:[{materials:3}]}}]);
const operation = {kind:'call',session:'stock',command:'experiment',args:{cell:0,design:{a:0,b:1,fraction:50,porosity:.2,aspect:1,orientation:'parallel'}}};
const receipt = await client.transact('experiment-27',[operation]);
console.log(await client.read('stock','report'));
console.log(await client.receipt('experiment-27'));
```

`kind:'import'` uses the per-port restore argument contract from capabilities. It is an administrative trusted seeding operation, not a way to replenish a live session. There is no replace/reset/delete command for live sessions. The host can create a new isolated coordinator at a new world epoch. For MATTER the import and session snapshot include both `terrain` and `snapshot`. COMPILER imports `checkpoint`, MULTIPHYSICS imports `state`, others import `snapshot`.

A transaction executes ordered operations against a staged copy of each touched port. A newly opened port may be mutated later in the same batch. If any call fails, all staged state is discarded. MATTER `exhausted` also aborts the transaction (explicit difference from the legacy direct return value). Pure predictions, failed transactions, and diagnostic reads are not journaled. No implicit commit of `invoke` outputs. No callback into rendering while a transaction is in progress. Original receipts are detached and retained; identical retries return the original receipt even after later mutations. Same ID with different serialized operation sequence is refused. Exact encoding retains object key order, so preserve the original operations for retry. TRANSFORMATION also has its own operation ID idempotence; these are two separate scopes.

### Checkpoint and recovery

```js
const checkpoint = await client.checkpoint();
const restored = new HydrosClient(createHydrosProtocol());
await restored.restore(JSON.parse(JSON.stringify(checkpoint)));
```

`{format:'hydros-session-v1',payload:string}` contains schema version, exact engine version, accepted transaction journal and port state witnesses. Restore replays the journal and compares the resulting state witnesses. Receipts are reconstructed from successful transactions. The payload is an opaque string, so JSON wrapping preserves `-0` even though ordinary JSON serializers may not. `encodeHydros`/`decodeHydros` implement strict finite JSON values, reject sparse arrays, accessors, cycles, unsupported types and unsafe object keys. JSON parsing is not signature verification and does not reject duplicate textual keys before JSON.parse normalization. Older solver-specific snapshots may already normalize signed zero; the session codec cannot restore lost bits. Only 1.0.0 journal replay is promised; use the explicit per-port import contract for legacy states. No tamper-proof guarantee: someone who replaces the journal and state witnesses consistently may create a different valid checkpoint. Validate external origin and protect saves at the host.

Capacity: 64 sessions, 16 operations per batch, 2,048 successful transactions, MATTER 4,096 terrain cells per unified session, 1,000,000 JSON entries, depth 64, 32 Mi UTF-16 code units per encoded value, aggregate receipt encodings at most 32 Mi code units. Conservative aggregate journal+state limit below 8 Mi code units and global complexity preflight; reject before publish. Individual port work limits still apply. The session does not cap total CPU across all workers or provide network-level protection. No automatic journal compaction; host must plan epochs and keep a durable old transaction-ID index when changing epochs. No cross-process atomicity or database durability.

## Staging performance

Inventory and COMPILER use validated in-memory `fork()` methods; their immutable private descriptors/branches are shared and mutable containers copied. `fork` is an alternative candidate state, not a grant of physical matter. The two protocol factories offer a local `.fork()` function, not a remote command. Other ports restore touched snapshots; nonphysical cache counters (e.g. CAUSALITY) may reset on staging. No change to historical equations or physical snapshots. Each accepted transaction captures touched-state witnesses and retains receipts. This intentionally trades performance for atomicity and verifiability. Batch up to 16 operations per transaction; use native persistent solver APIs for trusted high-frequency simulation and commit at appropriate host barriers. Do not route every animation frame through a full transaction or serialize every report. The joint session is not the previous generalized multiphysics compiler.

## Worker and other languages

```js
import {HydrosClient,workerTransport} from './index.js';
const worker = new Worker(new URL('./integration-worker.js',import.meta.url),{type:'module'});
const transport = workerTransport(worker);
const client = new HydrosClient(transport);
console.log(await client.capabilities());
```

The Worker accepts structured clone. Node's `worker_threads.Worker` is also supported and tested. A client serializes its requests. Transport rejection, timeout or mismatched response locks the client to avoid blind resubmission; a normal protocol refusal does not. Reconnect to the **same surviving authority** and query `receipt(transactionId)` or restore a trusted durable checkpoint. Missing receipt on a new empty authority proves nothing about an old crashed authority. `workerTransport.close()` detaches listeners, not the worker itself. Use one client/transport per worker. No retry timer by default. Local subprocess JSONL: `node integration-stdio.js`; Python example `python3 examples/integration-python.py`. JSONL is a trusted local interface, not a network daemon. Use `encodeHydros` for JS signed-zero-sensitive transport, keep opaque checkpoint payload intact in other languages.

## Reproducible validation

- `npm test` executes old and new tests.
- `npm run benchmark:integration -- ../HYDROS-Physics-Framework-0.9.0` compares the nine stateful ports to 0.9.0, including state witnesses and continuations. Without a neighboring previous release the benchmark compares to native 1.0.0 and explicitly records that reference version.
- `node examples/integration-host.js` demonstrates preview, commit, receipt, detached output projection and audit with fixtures. It is not a real ZETA discovery or MORPHOS integration.
- `python3 examples/integration-python.py` tests the local JSONL protocol.
- `npm run serve`, then `http://127.0.0.1:8080/lab/integration.html` for a Worker-driven cut, rollback, retry and checkpoint lab.

Measured results in `results/integration/benchmark.json`, `compatibility.json` and `tests.txt`. Browser UI and phone performance have not been verified. See model-specific docs for physical limitations. No Lean certificate is claimed.
