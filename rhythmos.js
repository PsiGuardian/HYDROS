// Regional contractile oscillator, normalized units and integer reserve debits.
// No new reserve, no SI pressure claim, no closed vascular circuit.
import {createCirculation,assertCirculation,stepCirculation,stepCirculationObserved,circulationFromStocks} from './circulation.js';
const sum=a=>a.reduce((x,y)=>x+y,0),nat=x=>Number.isSafeInteger(x)&&x>=0;
const ok=(b,m)=>{if(!b)throw Error('HYDROS RHYTHMOS: '+m);};
const wrap=x=>((x%256)+256)%256,delta=x=>wrap(x+128)-128;
export const rhythmosContractionAmplitude=p=>Math.max(0,128-Math.abs(p-128));
const contraction=rhythmosContractionAmplitude;
function descriptors(g){const d=g.contractile;ok(g.anatomia===1&&d?.version===1&&d.regions.length===g.regions.length&&d.regions.every((r,i)=>r.id===g.regions[i].id&&r.attachment===g.regions[i].attachment&&r.weight===g.regions[i].weight&&nat(r.offset)&&r.offset<256)&&JSON.stringify(d.links)===JSON.stringify(g.edges.map(({from,to})=>({from,to}))),'attachments');return d.regions;}
const identity=g=>({species:g.species,regionIds:g.regions.map(r=>r.id)});
const passive=s=>({version:1,stocks:s.stocks,deficit:s.deficit,stress:s.stress,last:s.last});
function mismatch(g,phases){const d=descriptors(g),ids=g.regions.map(r=>r.id);return g.edges.reduce((m,e)=>{const i=ids.indexOf(e.from),j=ids.indexOf(e.to);return Math.max(m,Math.abs(delta(phases[j]-d[j].offset-phases[i]+d[i].offset))/128);},0);}
// Passive metrics evaluated for a new distribution without inventing a second inventory.
function withStocks(g,s,stocks){return {...s,...circulationFromStocks(g,stocks),version:3};}
export function createRhythmos(g,total){const d=descriptors(g),phase=d.map(r=>r.offset);return {...createCirculation(g,total),...identity(g),version:3,rhythm:{phase,amplitude:phase.map(()=>0),paid:phase.map(()=>0),cost:0,requested:0,desync:0}};}
export function assertRhythmos(g,s,total){const d=descriptors(g),r=s?.rhythm;ok(s?.version===3&&s.species===g.species&&JSON.stringify(s.regionIds)===JSON.stringify(identity(g).regionIds),'identity');assertCirculation(g,passive(s),total);ok(r&&Array.isArray(r.phase)&&r.phase.length===d.length&&r.phase.every(p=>nat(p)&&p<256)&&Array.isArray(r.amplitude)&&r.amplitude.length===d.length&&r.amplitude.every((v,i)=>nat(v)&&v<=contraction(r.phase[i]))&&Array.isArray(r.paid)&&r.paid.length===d.length&&r.paid.every((v,i)=>nat(v)&&v<=contraction(r.phase[i])*d[i].weight*12)&&nat(r.cost)&&sum(r.paid)===r.cost&&nat(r.requested)&&r.cost<=r.requested&&r.requested<=200000&&(r.requested===0?r.cost===0&&r.amplitude.every(x=>x===0):r.requested===sum(r.phase.map((p,i)=>contraction(p)*d[i].weight*12))&&r.amplitude.every((v,i)=>v===Math.floor(r.paid[i]/(d[i].weight*12))))&&r.desync===mismatch(g,r.phase),'cycle');return true;}
// Advance from a simultaneous phase snapshot. Perturbation is a bounded signed input
// to the physical port (not an automatic mapping from any of the game's waves).
export function activateRhythmos(g,s,perturbation=0,relaxed=false){const total=sum(s.stocks);assertRhythmos(g,s,total);ok(Number.isInteger(perturbation)&&Math.abs(perturbation)<=32,'perturbation');ok(typeof relaxed==='boolean','relaxed');const d=descriptors(g),ids=s.regionIds,old=s.rhythm.phase,adj=ids.map(()=>[]);for(const e of g.edges){const i=ids.indexOf(e.from),j=ids.indexOf(e.to);adj[i].push(j);adj[j].push(i);}
 const phase=old.map((p,i)=>{const error=adj[i].map(j=>delta(old[j]-d[j].offset-p+d[i].offset));const correction=error.length?Math.round(sum(error)/error.length/(relaxed?2:4)):0;return wrap(p+32+correction-Math.round(8*s.deficit[i])+(i%2===0?perturbation:-perturbation));});
 const stocks=s.stocks.slice(),amplitude=[],payments=[];let cost=0,requested=0;
 for(let i=0;i<stocks.length;i++){const a=contraction(phase[i]),want=a*d[i].weight*12;const paid=Math.min(want,stocks[i]);requested+=want;cost+=paid;stocks[i]-=paid;payments.push(paid);amplitude.push(want?Math.floor(a*paid/want):0);}
 const next=withStocks(g,s,stocks);next.rhythm={phase,amplitude,paid:payments,cost,requested,desync:mismatch(g,phase)};assertRhythmos(g,next,total-cost);return next;
}
function transportRhythmos(g,s,total,observe=false){assertRhythmos(g,s,sum(s.stocks));const ids=s.regionIds,a=s.rhythm.amplitude;const effective={...g,edges:g.edges.map(e=>{const i=ids.indexOf(e.from),j=ids.indexOf(e.to);return {...e,radius:e.radius*(1-.35*(a[i]+a[j])/256)};})};const drive=a.map(v=>v*500);const out=observe?stepCirculationObserved(effective,passive(s),total,drive):{state:stepCirculation(effective,passive(s),total,drive)};const next={...s,...out.state,version:3};assertRhythmos(g,next,total);return observe?{state:next,transport:out.transport}:next;}
export function stepRhythmos(g,s,total){return transportRhythmos(g,s,total);}
export function stepRhythmosObserved(g,s,total){return transportRhythmos(g,s,total,true);}
export const rhythmicCirculationPort=Object.freeze({version:3,create:createRhythmos,activate:activateRhythmos,step:stepRhythmos,assert:assertRhythmos,penalty:s=>.6*s.stress+.1*s.rhythm.desync});

// v4 keeps the physical v3 checkpoint schema; relaxation is a bounded host observation.
export const resilientCirculationPort=Object.freeze({...rhythmicCirculationPort,version:4});
