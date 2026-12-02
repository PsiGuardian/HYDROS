// ADAPTATIO: local observed response, not causal plant identification.
// Rates at consecutive accepted sample boundaries; effort actually applied in prior sample.
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
export function validateAdaptResponse(r,q){
 return Number.isFinite(r.rate)&&Number.isFinite(r.effort)&&Number.isFinite(r.sensitivity)&&Math.abs(r.sensitivity)<=1e5&&Number.isFinite(r.scale)&&r.scale>=q.minScale&&r.scale<=1&&Number.isSafeInteger(r.samples)&&r.samples>=0&&r.samples<=1e9;
}
export function adaptResponse(old,current,dt,q,comparable){
 let scale=old?.scale??1,sensitivity=old?.sensitivity??0,samples=old?.samples??0;
 if(comparable&&old&&Math.abs(old.effort)>=q.minEffort){
  // Includes contacts, other motors and constraints: use as a conservative response indicator only.
  const observed=clamp((current.rate-old.rate)/(dt*old.effort),-1e5,1e5);
  const alpha=-Math.expm1(-dt/q.responseTimeS);
  sensitivity=samples===0?observed:clamp(sensitivity+alpha*(observed-sensitivity),-1e5,1e5);
  samples=Math.min(1e9,samples+1);
  if(sensitivity < -q.deadband)scale=clamp(scale-q.adjustRatePerS*dt,q.minScale,1);
  else if(sensitivity > q.deadband)scale=clamp(scale+q.adjustRatePerS*dt,q.minScale,1);
 }
 return {rate:current.rate,effort:current.effort,sensitivity,scale,samples};
}
