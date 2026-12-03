// STABILITAS v1 — read-only, replay-verified sampled contact evidence.
import {cinematicaPhysicalWorldPort as world} from './physical-world.js';
import {observeReconstructionContact} from './cohaerentia.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS STABILITAS: '+m);};
export function observeReconstructionStability(s,q){
 req(q&&Number.isSafeInteger(q.fromRevision)&&q.fromRevision>=0&&q.fromRevision<s.revision&&Number.isFinite(q.minDurationS)&&q.minDurationS>0&&Number.isFinite(q.maxSampleIntervalS)&&q.maxSampleIntervalS>0&&Number.isInteger(q.minSamples)&&q.minSamples>=1&&Object.keys(q).length===5&&q.contact,'explicit temporal policy required');
 const checkpoint=world.checkpoint(s);
 req(checkpoint.journal.length-q.fromRevision<=4096,'sample window cap');
 let state=world.restore({...checkpoint,journal:checkpoint.journal.slice(0,q.fromRevision)});
 let previous=observeReconstructionContact(state,q.contact),durationS=0,samples=0;
 const trace=[];
 for(const command of checkpoint.journal.slice(q.fromRevision)){
  const next=world.step(state,command).state;
  const observed=observeReconstructionContact(next,q.contact);
  const dt=next.mechanics.timeS-state.mechanics.timeS;
  const passed=command.kind==='advance'&&dt>0&&dt<=q.maxSampleIntervalS+1e-12&&previous?.instantaneousCandidate===true&&observed?.instantaneousCandidate===true;
  if(passed){durationS+=dt;samples++;}else{durationS=0;samples=0;}
  trace.push({revision:next.revision,kind:command.kind,timeS:next.mechanics.timeS,dt,passed,checks:observed?.checks??null,maxGapM:observed?.observation.maxGapM??null,maxRelativeAnchorSpeedMps:observed?.observation.maxRelativeAnchorSpeedMps??null});
  state=next;previous=observed;
 }
 return {version:1,revision:s.revision,fromRevision:q.fromRevision,policy:JSON.parse(JSON.stringify(q)),durationS,samples,qualified:previous?.instantaneousCandidate===true&&durationS+1e-12>=q.minDurationS&&samples>=q.minSamples,trace,model:'replay-verified consecutive command-boundary samples; not internal substep or continuous-time proof; no reconstruction authorization'};
}
export const reconstructionStabilityPort=Object.freeze({version:1,observeContact:observeReconstructionContact,observeStability:observeReconstructionStability});
