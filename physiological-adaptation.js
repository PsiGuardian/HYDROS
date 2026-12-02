// ADAPTATIO: native receipt-derived experience and bounded durable calibration.
const MAX=1000000,req=(x,m)=>{if(!x)throw RangeError('HYDROS ADAPTATIO: '+m)};
const nat=(x,m=Number.MAX_SAFE_INTEGER)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const copy=x=>JSON.parse(JSON.stringify(x));
export function validateAdaptation(p){
 req(p&&Object.keys(p).length===6&&nat(p.windowSamples,128)&&p.windowSamples>=4&&nat(p.stepPPM,100000)&&p.stepPPM>0&&nat(p.minTargetPPM,MAX)&&p.minTargetPPM>0&&nat(p.maxTargetPPM,MAX-1)&&p.minTargetPPM<p.maxTargetPPM&&nat(p.initialConductancePPM,MAX)&&p.initialConductancePPM>0&&nat(p.workUJPer1000PPM,1000000)&&p.workUJPer1000PPM>0,'adaptation policy');
 return p;
}
export function adaptationState(s,n){
 const p=n.pump?.regulation?.adaptation;if(!p)return null;
 validateAdaptation(p);
 const nominal=n.pump.regulation.targetFillPPM;
 req(nominal>=p.minTargetPPM&&nominal<=p.maxTargetPPM,'initial target outside adaptation envelope');
 const targets=n.compartments.map(c=>({bodyId:c.bodyId,targetFillPPM:nominal}));
 const edges=n.edges.map(e=>({edgeId:e.id,conductancePPM:p.initialConductancePPM}));
 let samples=[],lastAdaptationSample=0,workUJ=0,adaptations=0,totalSamples=0;
 const lifetime=new Map(targets.map(x=>[x.bodyId,{pulseIds:new Set(),exposedSamples:0,deficitGramSamples:0,unmetVitalUJ:0}]));
 for(const entry of s.journal){
  const r=entry.receipt.result;
  if(entry.receipt.kind==='advance')for(const q of r.regionalVital??[])if(q.networkId===n.id&&lifetime.has(q.bodyId))lifetime.get(q.bodyId).unmetVitalUJ+=q.unmetUJ;
  if(r.networkId!==n.id)continue;
  if(entry.receipt.kind==='circulate-material'&&r.regulation){
   totalSamples++;
   for(const q of r.regulation.regions){const m=lifetime.get(q.bodyId);if(m)m.deficitGramSamples+=q.deficitG;}
   for(const q of r.perturbation?.regions??[]){const m=lifetime.get(q.bodyId);if(m&&q.exposurePPM>0){m.exposedSamples++;for(const id of q.pulseIds??[])m.pulseIds.add(id);}}
   samples.push(r);if(samples.length>p.windowSamples)samples.shift();
  }else if(entry.receipt.kind==='adapt-physiology'){
   const q=r.change,list=q.kind==='target'?targets:edges,key=q.kind==='target'?'bodyId':'edgeId',field=q.kind==='target'?'targetFillPPM':'conductancePPM';
   const row=list.find(x=>x[key]===q.id);req(row&&row[field]===q.beforePPM&&nat(q.afterPPM,MAX)&&nat(r.workUJ)&&r.sample>lastAdaptationSample,'adaptation receipt');
   row[field]=q.afterPPM;lastAdaptationSample=r.sample;workUJ+=r.workUJ;adaptations++;
  }
 }
 const regions=targets.map(x=>{
  const rows=samples.map(r=>r.regulation.regions.find(y=>y.bodyId===x.bodyId)).filter(Boolean),life=lifetime.get(x.bodyId);
  return {...x,observations:rows.length,deficitSamples:rows.filter(r=>r.deficitG>0).length,deficitGramSamples:rows.reduce((a,r)=>a+r.deficitG,0),meanDeficitPPM:rows.length?Math.floor(rows.reduce((a,r)=>a+r.deficitPPM,0)/rows.length):0,
  exposedSamples:samples.filter(r=>r.perturbation?.regions.some(y=>y.bodyId===x.bodyId&&y.exposurePPM>0)).length,lifetimeExposedSamples:life.exposedSamples,observedPulseIds:[...life.pulseIds].sort(),lifetimeDeficitGramSamples:life.deficitGramSamples,lifetimeUnmetVitalUJ:life.unmetVitalUJ};
 });
 const edgeHistory=edges.map(x=>{const e=n.edges.find(e=>e.id===x.edgeId),pulseIds=[...new Set([...lifetime.get(e.a).pulseIds,...lifetime.get(e.b).pulseIds])].sort();return {...x,observedPulseIds:pulseIds,requestedSamples:samples.filter(r=>r.candidates.some(q=>q.edgeId===x.edgeId&&q.regulation?.urgencyPPM>0&&q.regulation.capG>0)).length,servedSamples:samples.filter(r=>r.selected?.edgeId===x.edgeId).length,transportedG:samples.reduce((a,r)=>a+(r.selected?.edgeId===x.edgeId?r.selected.grams:0),0),exposedSamples:samples.filter(r=>r.candidates.some(q=>q.edgeId===x.edgeId&&(q.vascularFactorPPM??MAX)<MAX)).length};});
 return {version:1,policy:copy(p),samples:samples.length,totalSamples,firstSample:samples[0]?.ledger.samples??null,lastSample:samples.at(-1)?.ledger.samples??0,lastAdaptationSample,adaptations,workUJ,regions,edges:edgeHistory,model:'bounded recent sampled history; not continuous exposure integral'};
}
export function adaptationProposal(memory,kind,id){
 req(memory&&memory.samples===memory.policy.windowSamples&&memory.lastSample-memory.lastAdaptationSample>=memory.policy.windowSamples,'fresh full evidence window required');
 const p=memory.policy;
 let beforePPM,afterPPM;
 if(kind==='target'){
  const r=memory.regions.find(r=>r.bodyId===id);req(r&&r.deficitSamples===p.windowSamples&&r.meanDeficitPPM>0&&r.exposedSamples===0,'persistent unperturbed target deficit required');
  beforePPM=r.targetFillPPM;afterPPM=Math.max(p.minTargetPPM,beforePPM-p.stepPPM);
 }else if(kind==='conductance'||kind==='post-psi-conductance'){
  const e=memory.edges.find(e=>e.edgeId===id);req(e&&e.requestedSamples===p.windowSamples&&e.exposedSamples===0,'persistent unattenuated transport demand required');
  if(kind==='post-psi-conductance')req(e.observedPulseIds?.length>=2,'two witnessed external pulses required');
  beforePPM=e.conductancePPM;afterPPM=Math.min(MAX,beforePPM+p.stepPPM);
 }else req(false,'adaptation kind');
 req(beforePPM!==afterPPM,'adaptation envelope exhausted');
 const workUJ=Math.ceil(Math.abs(afterPPM-beforePPM)/1000)*p.workUJPer1000PPM;
 return {kind:kind==='post-psi-conductance'?'conductance':kind,id,beforePPM,afterPPM,workUJ,sample:memory.lastSample,...(kind==='post-psi-conductance'?{trigger:'post-psi-recovery'}:{})};
}
