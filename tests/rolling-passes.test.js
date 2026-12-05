import test from 'node:test';
import assert from 'node:assert/strict';
import {planRollingPasses,planRollingCompaction} from '../rolling-compaction.js';
import {loadCapability} from '../plugin.js';
const base={areaM2:.025,solidM3:.0015,liquidM3:0,porosity:.4};
const law=[{pressurePa:10000,porosity:.4},{pressurePa:120000,porosity:.25}];
// Analytic overlap of a 1 m by .025 m rectangle crossing a unit grid boundary.
function run(cuts,planner=planRollingPasses){
 const soil=new Map();let passState=null,spent=0,other=0,loss=0,openMax=0;const receipts=[];
 for(let k=1;k<cuts.length;k++){
  const a=cuts[k-1],b=cuts[k],distanceM=b-a,rollingLossJ=400*distanceM;
  const motion={accepted:true,direction:1,distanceM,speedMps:1,rollingLossJ,wheels:Array.from({length:4},()=>({normalN:3000,pressurePa:120000,rollingLossJ:100*distanceM}))};
  const projections=Array.from({length:4},(_,j)=>({distanceM,direction:1,footprintAreaM2:.025,contacts:[{i:0,j,enterDistanceM:0,exitDistanceM:distanceM,peakAreaM2:.025*(1-a),areaDistanceM3:.025*(1-(a+b)/2)*distanceM},{i:1,j,enterDistanceM:0,exitDistanceM:distanceM,peakAreaM2:.025*b,areaDistanceM3:.025*(a+b)/2*distanceM}]}));
  const r=planner({motion,projections,passState,finalize:k===cuts.length-1,readColumn:(i,j)=>({...base,porosity:soil.get(`${i}:${j}`)??base.porosity}),soilFractionPPM:500000,compactionPa:20000,law});
  for(const c of r.changes)soil.set(`${c.i}:${c.j}`,c.porosityAfter);
  passState=r.passState??null;spent+=r.compactionUJ;other+=r.otherLossUJ;loss+=r.rollingLossUJ;openMax=Math.max(openMax,passState?.contacts.length??0);receipts.push(r);
  assert.equal(spent+other+(passState?.pendingUJ??0),loss);
 }
 return {soil,passState,spent,other,loss,openMax,receipts};
}
test('closed pass conserves peak and work across temporal subdivisions; legacy counterexample',async()=>{
 const whole=run([0,1]),split=run([0,.13,.5,.81,1]),legacy=run([0,.13,.5,.81,1],planRollingCompaction);
 assert.equal(whole.passState.pendingUJ,0);assert.equal(split.passState.pendingUJ,0);assert.equal(split.openMax,8);
 assert.equal(whole.soil.size,8);assert.equal(split.soil.size,8);
 for(const [k,v] of whole.soil)assert.ok(Math.abs(v-split.soil.get(k))<1e-8);
 assert.ok(Math.abs(whole.spent-split.spent)<=64);assert.ok(Math.abs(whole.spent-legacy.spent)>1);
 assert.equal(await loadCapability('rolling-compaction.planRollingPasses'),planRollingPasses);
});
test('incomplete contact persists only bounded peak/work, closure spends old allocation exactly once',()=>{
 const r=run([0,.5,1]);assert.equal(r.receipts[0].changes.length,0);assert.ok(r.receipts[0].pendingAfterUJ>0);assert.equal(r.receipts[1].pendingBeforeUJ,r.receipts[0].pendingAfterUJ);assert.equal(r.receipts[1].pendingAfterUJ,0);assert.equal(r.receipts[1].changes.length,8);
});
