// INSTRUMENTUM: receipt-derived reduced fatigue on passive material connectors.
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS INSTRUMENTUM: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
export function validateInstrumentFatigue(p){
 req(p&&Object.keys(p).length===2&&num(p.referenceLifeS,1e-6,1e9)&&num(p.exponent,1,8),'explicit fatigue policy');
 return copy(p);
}
export function instrumentHistory(s){
 const rows=new Map();
 for(const entry of s.journal){
  const r=entry.receipt.result;
  if(entry.receipt.kind==='funded-attach-joint'&&r.fatigue){
   req(!rows.has(r.jointId),'reused instrument joint identity');
   rows.set(r.jointId,{jointId:r.jointId,installationRevision:entry.receipt.revision,connectorBodyId:r.connectorBodyId,policy:validateInstrumentFatigue(r.fatigue),envelope:copy(r.constitutive),damage:0,samples:0,loadedSamples:0,peakForceN:0,peakTorqueNm:0,exposureS:0,status:'active'});
  }else if(entry.receipt.kind==='advance'){
   for(const d of r.instrumentLoads??[]){
    const x=rows.get(d.jointId);req(x&&x.status==='active'&&d.damageBefore===x.damage&&num(d.damageAfter,x.damage,1),'fatigue history closure');
    x.damage=d.damageAfter;x.samples+=d.samples;x.loadedSamples+=d.loadedSamples;x.exposureS+=d.durationS;x.peakForceN=Math.max(x.peakForceN,d.peakForceN);x.peakTorqueNm=Math.max(x.peakTorqueNm,d.peakTorqueNm);
    if(d.failed){x.status='fatigue-released';x.failureRevision=entry.receipt.revision;}
   }
  }else if(entry.receipt.kind==='detach-joint'&&rows.has(r.jointId))rows.get(r.jointId).status='detached';
 }
 for(const x of rows.values())if(x.status==='active'&&!s.mechanics.joints.some(j=>j.id===x.jointId))x.status='removed-by-native-transformation';
 return [...rows.values()];
}
export function sampledInstrumentLoads(s,gripReports,substepS){
 const tracked=instrumentHistory(s).filter(x=>x.status==='active');
 return tracked.map(x=>{
  const e=x.envelope,p=x.policy,stresses=[];
  req(e.contactAreaM2>0&&e.radiusM>0&&e.stressPa>0,'installed contact envelope');
  let damage=x.damage,peakForceN=0,peakTorqueNm=0,loadedSamples=0;
  for(const sample of gripReports){
   const reports=sample.constraints.flatMap(c=>c.joints??[]).filter(j=>j.id===x.jointId);
   req(reports.length===1,'native joint sample missing');
   const r=reports[0];
   req(num(r.peakForceN,0,1e15)&&num(r.peakTorqueNm,0,1e15),'native load measurement');
   const tractionPa=r.peakForceN/e.contactAreaM2,torqueProxyPa=r.peakTorqueNm/(e.contactAreaM2*e.radiusM),stressProxyPa=Math.max(tractionPa,torqueProxyPa),utilization=stressProxyPa/e.stressPa;
   const strainProxy=stressProxyPa/Math.min(...e.materials.map(m=>m.youngPa));
   const increment=substepS/p.referenceLifeS*Math.pow(utilization,p.exponent);
   req(Number.isFinite(increment)&&Number.isFinite(strainProxy),'fatigue estimate overflow');
   damage=Math.min(1,damage+increment);if(stressProxyPa>0)loadedSamples++;
   peakForceN=Math.max(peakForceN,r.peakForceN);peakTorqueNm=Math.max(peakTorqueNm,r.peakTorqueNm);
   stresses.push({outerSubstep:sample.outerSubstep,peakForceN:r.peakForceN,peakTorqueNm:r.peakTorqueNm,tractionPa,torqueProxyPa,stressProxyPa,elasticStrainProxy:strainProxy,utilization,impulseOnANs:copy(r.impulseOnANs),impulseOnBNs:copy(r.impulseOnBNs),damageIncrement:increment});
  }
  return {jointId:x.jointId,damageBefore:x.damage,damageAfter:damage,samples:stresses.length,loadedSamples,durationS:stresses.length*substepS,peakForceN,peakTorqueNm,stresses,failed:damage===1,model:'peak-load exposure proxy on original face; no stress field, cycle counting, strain state or fracture energy'};
 });
}
