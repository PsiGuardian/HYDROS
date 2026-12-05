// Local, reduced drained compaction. No store, scheduler or world scan.
import {compileColumnCompaction} from './spatial-matter.js';
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS ROLLING COMPACTION: '+m);};
const n=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const near=(a,b)=>Math.abs(a-b)<=1e-9*Math.max(1e-6,Math.abs(a),Math.abs(b));
const index=x=>Number.isSafeInteger(x)&&Math.abs(x)<=1e10;
export const MAX_ROLLING_CONTACTS=8192;
// Trusted caller supplies the fresh accepted native motion and aligned geometric
// projections. This is a staged query, not permission to spend the receipt twice.
export function planRollingCompaction({motion,projections,readColumn,soilFractionPPM,compactionPa,law,maxContacts=MAX_ROLLING_CONTACTS}={}){
 check(motion?.accepted===true&&n(motion.distanceM,1e-6,1e5)&&n(motion.rollingLossJ,0,1e9)&&Array.isArray(motion.wheels)&&motion.wheels.length===4,'motion');
 check(Array.isArray(projections)&&projections.length===4&&typeof readColumn==='function'&&Number.isInteger(soilFractionPPM)&&n(soilFractionPPM,0,1e6)&&Number.isInteger(maxContacts)&&n(maxContacts,1,MAX_ROLLING_CONTACTS),'policy');
 const compact=compileColumnCompaction({law,compactionPa});
 const lossUJ=Math.floor(motion.rollingLossJ*1e6);
 let allocatedUJ=0,seen=0,localLossUJ=0;const cells=new Map();
 for(let w=0;w<4;w++){
  const wheel=motion.wheels[w],p=projections[w];
  check(wheel&&n(wheel.normalN,0,1e8)&&n(wheel.pressurePa,0,1e12)&&n(wheel.rollingLossJ,0,1e9)&&p&&near(p.distanceM,motion.distanceM)&&p.direction===motion.direction&&n(p.footprintAreaM2,1e-8,1e6)&&near(wheel.pressurePa*p.footprintAreaM2,wheel.normalN)&&Array.isArray(p.contacts),'projection');
  seen+=p.contacts.length;check(seen<=maxContacts,'contact budget');
  const wheelLossUJ=Math.floor(wheel.rollingLossJ*1e6);localLossUJ+=wheelLossUJ;
  // Exact integer fraction of already accounted rolling loss; no motor debit.
  const budget=Number(BigInt(wheelLossUJ)*BigInt(soilFractionPPM)/1000000n);
  allocatedUJ+=budget;const expected=p.footprintAreaM2*p.distanceM,keys=new Set();let total=0;
  for(const c of p.contacts){
   check(c&&index(c.i)&&index(c.j)&&n(c.enterDistanceM,0,p.distanceM)&&n(c.exitDistanceM,0,p.distanceM)&&c.exitDistanceM>c.enterDistanceM&&n(c.peakAreaM2,1e-18,p.footprintAreaM2+1e-12)&&n(c.areaDistanceM3,1e-24,expected+1e-12)&&c.areaDistanceM3<=c.peakAreaM2*(c.exitDistanceM-c.enterDistanceM)+1e-12,'contact');
   const key=`${c.i}:${c.j}`;check(!keys.has(key),'duplicate contact');keys.add(key);total+=c.areaDistanceM3;
  }
  check(near(total,expected),'contact measure');
  let prefix=0,distributed=0;
  for(let i=0;i<p.contacts.length;i++){
   const c=p.contacts[i];prefix+=c.areaDistanceM3;
   const next=i===p.contacts.length-1?budget:Math.min(budget,Math.floor(budget*(prefix/total)));
   const workUJ=next-distributed;distributed=next;
   const key=`${c.i}:${c.j}`,rows=cells.get(key)??[];
   rows.push({...c,w,workUJ,normalLoadN:wheel.pressurePa*c.peakAreaM2});cells.set(key,rows);
  }
 }
 check(near(motion.wheels.reduce((s,w)=>s+w.rollingLossJ,0),motion.rollingLossJ)&&localLossUJ<=lossUJ&&allocatedUJ<=lossUJ,'rolling loss');
 const changes=[];let spentUJ=0,reads=0,queries=0,atEnvelope=0,unfunded=0;
 for(const rows of cells.values()){
  rows.sort((a,b)=>a.enterDistanceM-b.enterDistanceM||a.w-b.w);
  // No superposition or invented order for simultaneous contacts on one column.
  for(let i=1;i<rows.length;i++)check(rows[i].enterDistanceM>=rows[i-1].exitDistanceM-1e-10,'simultaneous cell contacts unsupported');
  if(!rows.some(r=>r.workUJ)){unfunded+=rows.length;continue;}
  const {i,j}=rows[0],column=readColumn(i,j);reads++;
  check(column&&n(column.areaM2,1e-6,1e6)&&n(column.solidM3,0,1e6)&&n(column.liquidM3,0,1e6)&&n(column.porosity,0,.9),'column');
  let porosity=column.porosity,workUJ=0,volumeBeforeM3=null,volumeAfterM3=null;
  for(const r of rows){
   check(r.peakAreaM2<=column.areaM2+1e-12,'cell overlap');
   if(!r.workUJ){unfunded++;continue;}
   // Peak overlapped load distributed over the entire fixed cell: a reduced
   // uniform-pressure envelope, not resolved tyre stress or subdivision invariant.
   const q=compact({...column,porosity,normalLoadN:r.normalLoadN,availableWorkUJ:r.workUJ});queries++;
   if(!q.accepted){if(q.reason==='at-envelope'||q.reason==='saturated-or-excess-liquid')atEnvelope++;continue;}
   volumeBeforeM3??=q.volumeBeforeM3;volumeAfterM3=q.volumeAfterM3;porosity=q.porosityAfter;workUJ+=q.workUJ;
  }
  if(workUJ){spentUJ+=workUJ;changes.push({i,j,porosityBefore:column.porosity,porosityAfter:porosity,volumeBeforeM3,volumeAfterM3,workUJ});}
 }
 check(Number.isSafeInteger(spentUJ)&&spentUJ<=allocatedUJ,'compaction ledger');
 return {version:1,changes,rollingLossUJ:lossUJ,allocatedUJ,compactionUJ:spentUJ,otherLossUJ:lossUJ-spentUJ,subMicrojouleLossJ:motion.rollingLossJ-lossUJ/1e6,contacts:seen,cells:cells.size,reads,queries,atEnvelope,unfunded};
}
