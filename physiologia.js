// PHYSIOLOGIA: bounded sampled negative feedback, no parallel physical state.
import {validateAdaptation} from './physiological-adaptation.js';
const MAX=1000000,req=(x,m)=>{if(!x)throw RangeError('HYDROS PHYSIOLOGIA: '+m)};
const ppm=x=>Number.isSafeInteger(x)&&x>=0&&x<=MAX;
const clamp=x=>Math.max(0,Math.min(MAX,x));
export function validateRegulation(p){
 req(p&&typeof p==='object'&&!Array.isArray(p)&&Object.keys(p).every(k=>['targetFillPPM','minConductancePPM','minHeadPPM','rebalanceRateUJPerS','adaptation'].includes(k))&&(p.rebalanceRateUJPerS===undefined||Number.isSafeInteger(p.rebalanceRateUJPerS)&&p.rebalanceRateUJPerS>0&&p.rebalanceRateUJPerS<=1e9)&&ppm(p.targetFillPPM)&&p.targetFillPPM>0&&p.targetFillPPM<MAX&&ppm(p.minConductancePPM)&&ppm(p.minHeadPPM),'regulation policy');
 if(p.adaptation!==undefined){const a=validateAdaptation(p.adaptation);req(p.targetFillPPM>=a.minTargetPPM&&p.targetFillPPM<=a.maxTargetPPM,'initial target outside adaptation envelope');}
 return p;
}
export function regionalPressureSignal(c,p){
 const targetG=c.minG+Math.floor((c.maxG-c.minG)*p.targetFillPPM/MAX);
 const targetPressurePa=c.referencePressurePa+c.stiffnessPaPerG*(targetG-c.referenceG);
 const pressureErrorPa=targetPressurePa-c.pressurePa;
 const deficitPPM=clamp(Math.round(MAX*pressureErrorPa/(c.stiffnessPaPerG*Math.max(1,targetG-c.minG))));
 return {bodyId:c.bodyId,targetG,targetPressurePa,pressureErrorPa,deficitPPM,deficitG:Math.max(0,targetG-c.liquidG),donatableG:Math.max(0,c.liquidG-c.minG)};
}
export function edgeRegulation(from,to,p){
 const urgencyPPM=Math.max(0,to.deficitPPM-from.deficitPPM);
 const factor=floor=>floor+Math.floor((MAX-floor)*urgencyPPM/MAX);
 // Pressure target is a bound, not a source of fluid. A donor must have
 // actual material above its declared minimum and a lower relative deficit.
 const capG=urgencyPPM>0?Math.min(from.donatableG,to.deficitG):0;
 return {urgencyPPM,conductancePPM:capG>0?factor(p.minConductancePPM):0,headPPM:capG>0?factor(p.minHeadPPM):0,capG};
}
export function observePressureRegulation(compartments,p,adaptation=null){
 validateRegulation(p);
 const regions=compartments.map(c=>regionalPressureSignal(c,adaptation?{...p,targetFillPPM:adaptation.regions.find(r=>r.bodyId===c.bodyId).targetFillPPM}:p));
 return {version:1,policy:{...p},regions,totalDeficitG:regions.reduce((n,r)=>n+r.deficitG,0),status:regions.every(r=>r.deficitG===0)?'target-satisfied':'target-deficit',model:'bounded pressure feedback at native sample cadence; no setpoint guarantee'};
}

// Nearest common translation preserving both world-space anchor separation
// and actual material support; restricted to axis-aligned box ball joints.
export function commonBoxAnchorMigration(a,b,j,maxShiftM=.05){
 req(j?.kind==='ball'&&[a,b].every(x=>x?.shape?.kind==='box'&&JSON.stringify(x.orientation)==='[1,0,0,0]'&&x.shape.halfM.every(h=>Number.isFinite(h)&&h>0)),'common box ball-joint remodel');
 const u=j.anchorALocalM,v=j.anchorBLocalM;
 req([u,v].every(x=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite)),'anchor coordinates');
 const shift=u.map((x,i)=>{
  const lo=Math.max(-a.shape.halfM[i]-x,-b.shape.halfM[i]-v[i]),hi=Math.min(a.shape.halfM[i]-x,b.shape.halfM[i]-v[i]);
  req(lo<=hi,'no common supported anchor displacement');
  return Math.max(lo,Math.min(0,hi));
 });
 req(Math.hypot(...shift)<=maxShiftM,'remodel displacement limit');
 return {jointId:j.id,anchorALocalM:u.map((x,i)=>x+shift[i]),anchorBLocalM:v.map((x,i)=>x+shift[i])};
}
