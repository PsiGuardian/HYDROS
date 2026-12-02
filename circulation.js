// Conservative regional transport of integer micro-reserve points. No SI energy conversion.
const ok=(b,m)=>{if(!b)throw Error('HYDROS CIRCULATIO: '+m);};
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const sum=xs=>xs.reduce((a,b)=>a+b,0);
function graph(g){ok(g?.version===1&&Array.isArray(g.regions)&&g.regions.length>=2&&g.regions.length<=32&&Array.isArray(g.edges)&&g.edges.length<=128,'graph');const ids=g.regions.map(r=>r.id);ok(new Set(ids).size===ids.length&&ids.includes(g.source)&&g.regions.every(r=>typeof r.id==='string'&&Number.isInteger(r.weight)&&r.weight>0&&r.weight<=100&&r.position?.length===3&&r.position.every(Number.isFinite)),'regions');ok(g.edges.every(e=>ids.includes(e.from)&&ids.includes(e.to)&&e.from!==e.to&&Number.isFinite(e.length)&&e.length>0&&Number.isFinite(e.radius)&&e.radius>0),'edges');return ids;}
// Exact integer partition, deterministic tie break. Inputs are small bounded per-body stocks.
function split(n,weights){const w=sum(weights);if(!n)return weights.map(()=>0);ok(w>0,'empty allocation');const products=weights.map(x=>BigInt(n)*BigInt(x)),den=BigInt(w);let out=products.map(x=>Number(x/den));let left=n-sum(out);const order=products.map((x,i)=>({i,r:Number(x%den)})).sort((a,b)=>b.r-a.r||a.i-b.i);for(let i=0;i<left;i++)out[order[i].i]++;return out;}
function metrics(g,stocks){const total=sum(stocks),target=split(Math.min(total,40_000_000),g.regions.map(r=>r.weight));const deficit=target.map((n,i)=>n?Math.max(0,1-stocks[i]/n):0);return {deficit,stress:Math.max(...deficit)};}
export function createCirculation(g,total){graph(g);ok(nat(total)&&total<=100_000_000,'total');const stocks=split(total,g.regions.map(r=>r.weight));return {version:1,stocks,...metrics(g,stocks),last:null};}
export function assertCirculation(g,s,total){graph(g);ok(s?.version===1&&Array.isArray(s.stocks)&&s.stocks.length===g.regions.length&&s.stocks.every(nat)&&sum(s.stocks)===total&&nat(total)&&total<=100_000_000,'stock');const m=metrics(g,s.stocks);ok(s.stress===m.stress&&JSON.stringify(s.deficit)===JSON.stringify(m.deficit),'deficit');if(s.last!==null){const r=s.last;ok(r&&[r.before,r.after,r.input,r.output,r.moved].every(nat)&&r.after===total&&r.before+r.input-r.output===r.after,'receipt');}return true;}
function transport(g,s,total,drive=null,observe=false){const ids=graph(g),before=sum(s.stocks);assertCirculation(g,s,before);ok(nat(total)&&total<=100_000_000,'total');const input=Math.max(0,total-before),output=Math.max(0,before-total),stock=s.stocks.slice();const sourceIndex=ids.indexOf(g.source);stock[sourceIndex]+=input;const loss=output?split(output,stock):stock.map(()=>0);if(output){for(let i=0;i<stock.length;i++)stock[i]-=loss[i];}
 // One explicit passive transport sweep. Resistance is a relative design coefficient, not Pa s/m^3.
 const moves=g.edges.map(e=>{let i=ids.indexOf(e.from),j=ids.indexOf(e.to);let diff=stock[i]/g.regions[i].weight-stock[j]/g.regions[j].weight+(drive?drive[i]-drive[j]:0);if(diff<0){[i,j]=[j,i];diff=-diff;}const resistance=e.length/Math.pow(e.radius/.03,4);const n=Math.min(stock[i],Math.floor(diff*Math.min(g.regions[i].weight,g.regions[j].weight)*Math.min(.25,.05/resistance)));return {i,j,n};});
 for(let i=0;i<stock.length;i++){const outgoing=moves.filter(m=>m.i===i);const requested=sum(outgoing.map(m=>m.n));if(requested>stock[i])split(stock[i],outgoing.map(m=>m.n)).forEach((n,j)=>outgoing[j].n=n);}
 const next=stock.slice();for(const m of moves){next[m.i]-=m.n;next[m.j]+=m.n;}const result={version:1,stocks:next,...metrics(g,next),last:{before,after:total,input,output,moved:sum(moves.map(m=>m.n))}};assertCirculation(g,result,total);if(!observe)return result;return {state:result,transport:{unit:'micro-reserve-point',timeBasis:'one-native-transport-sweep',edges:moves.map((m,index)=>({edgeIndex:index,fromRegionId:ids[m.i],toRegionId:ids[m.j],transferredMicroReserve:m.n})),regions:ids.map((regionId,i)=>({regionId,beforeMicroReserve:s.stocks[i],inputMicroReserve:i===sourceIndex?input:0,outputMicroReserve:loss[i],afterMicroReserve:next[i]})),movedMicroReserve:result.last.moved}};}
export function stepCirculation(g,s,total,drive=null){return transport(g,s,total,drive);}
export function stepCirculationObserved(g,s,total,drive=null){return transport(g,s,total,drive,true);}
// Bounded physiological penalty from the prior distribution; no separate reserve debit.
export const circulationPort=Object.freeze({version:1,create:createCirculation,step:stepCirculation,assert:assertCirculation,penalty:s=>.6*s.stress});

// v2 binds stocks to stable anatomy identities; transport remains the native conservative solver.
function anatomyIds(g){graph(g);ok(g.anatomia===1&&typeof g.species==='string','anatomical graph');return g.regions.map(r=>r.id);}
function legacyState(s){const {regionIds,species,...v}=s;return {...v,version:1};}
function bind(g,s){return {...s,version:2,species:g.species,regionIds:anatomyIds(g)};}
export function createAnatomicalCirculation(g,total){anatomyIds(g);return bind(g,createCirculation(g,total));}
export function assertAnatomicalCirculation(g,s,total){ok(s?.version===2&&s.species===g.species&&JSON.stringify(s.regionIds)===JSON.stringify(anatomyIds(g)),'anatomical identity');return assertCirculation(g,legacyState(s),total);}
export function stepAnatomicalCirculation(g,s,total){assertAnatomicalCirculation(g,s,sum(s.stocks));return bind(g,stepCirculation(g,legacyState(s),total));}
export const anatomicalCirculationPort=Object.freeze({version:2,create:createAnatomicalCirculation,step:stepAnatomicalCirculation,assert:assertAnatomicalCirculation,penalty:circulationPort.penalty});

// Same native deficit calculation for externally debited regional stocks.
export function circulationFromStocks(g,stocks){graph(g);ok(Array.isArray(stocks)&&stocks.length===g.regions.length&&stocks.every(nat)&&sum(stocks)<=100_000_000,'stock');return {version:1,stocks:stocks.slice(),...metrics(g,stocks),last:null};}

export function stepAnatomicalCirculationObserved(g,s,total){assertAnatomicalCirculation(g,s,sum(s.stocks));const out=stepCirculationObserved(g,legacyState(s),total);return {...out,state:bind(g,out.state)};}
