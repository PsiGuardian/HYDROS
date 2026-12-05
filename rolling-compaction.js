// Local, reduced drained compaction. No store, scheduler or world scan.
import {compileColumnCompaction} from './spatial-matter.js';
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS ROLLING COMPACTION: '+m);};
const n=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const near=(a,b)=>Math.abs(a-b)<=1e-9*Math.max(1e-6,Math.abs(a),Math.abs(b));
const index=x=>Number.isSafeInteger(x)&&Math.abs(x)<=1e10;
export const MAX_ROLLING_CONTACTS=8192;
// Trusted caller supplies the fresh accepted native motion and aligned geometric
// projections. This is a staged query, not permission to spend the receipt twice.
function partitionRollingContacts({motion,projections,soilFractionPPM,maxContacts=MAX_ROLLING_CONTACTS}={}){
 check(motion?.accepted===true&&n(motion.distanceM,1e-6,1e5)&&n(motion.rollingLossJ,0,1e9)&&Array.isArray(motion.wheels)&&motion.wheels.length===4,'motion');
 check(Array.isArray(projections)&&projections.length===4&&Number.isInteger(soilFractionPPM)&&n(soilFractionPPM,0,1e6)&&Number.isInteger(maxContacts)&&n(maxContacts,1,MAX_ROLLING_CONTACTS),'policy');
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
 for(const rows of cells.values()){
  rows.sort((a,b)=>a.enterDistanceM-b.enterDistanceM||a.w-b.w);
  for(let i=1;i<rows.length;i++)check(rows[i].enterDistanceM>=rows[i-1].exitDistanceM-1e-10,'simultaneous cell contacts unsupported');
 }
 return {cells,seen,lossUJ,allocatedUJ,subMicrojouleLossJ:motion.rollingLossJ-lossUJ/1e6};
}
function compactContacts(cells,readColumn,compact){
 check(typeof readColumn==='function','column reader');
 const changes=[];let spentUJ=0,reads=0,queries=0,atEnvelope=0,unfunded=0;
 for(const rows of cells.values()){
  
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
 return {changes,spentUJ,reads,queries,atEnvelope,unfunded};
}
export function planRollingCompaction(input={}){
 const {cells,seen,lossUJ,allocatedUJ,subMicrojouleLossJ}=partitionRollingContacts(input);
 const {changes,spentUJ,reads,queries,atEnvelope,unfunded}=compactContacts(cells,input.readColumn,compileColumnCompaction(input));
 check(Number.isSafeInteger(spentUJ)&&spentUJ<=allocatedUJ,'compaction ledger');
 return {version:1,changes,rollingLossUJ:lossUJ,allocatedUJ,compactionUJ:spentUJ,otherLossUJ:lossUJ-spentUJ,subMicrojouleLossJ,contacts:seen,cells:cells.size,reads,queries,atEnvelope,unfunded};
}

// A pass is a continuous exposure of one column to one wheel in one direction.
// A temporal subdivision is not a new pass. Only the currently open contacts
// survive the event; peak force and work are consolidated at physical closure.
export const MAX_OPEN_ROLLING_CONTACTS=256;
export function planRollingPasses(input={}){
 const {motion,passState=null,finalize=false}=input;
 const {cells,seen,lossUJ,allocatedUJ,subMicrojouleLossJ}=partitionRollingContacts(input);
 check(typeof finalize==='boolean','finalize flag');
 const prior=new Map(),closed=new Map(),open=[];
 let pendingBeforeUJ=0;
 if(passState!==null){
  check(passState?.version===1&&(passState.direction===1||passState.direction===-1)&&Array.isArray(passState.contacts)&&passState.contacts.length<=MAX_OPEN_ROLLING_CONTACTS,'pass state');
  for(const c of passState.contacts){
   check(c&&index(c.i)&&index(c.j)&&Number.isInteger(c.w)&&n(c.w,0,3)&&n(c.normalLoadN,0,1e8)&&n(c.peakAreaM2,1e-18,1e6)&&Number.isSafeInteger(c.workUJ)&&n(c.workUJ,0,1e15),'pending contact');
   const key=`${c.i}:${c.j}`;check(!prior.has(key),'duplicate pending column');prior.set(key,c);pendingBeforeUJ+=c.workUJ;
  }
  check(Number.isSafeInteger(pendingBeforeUJ)&&pendingBeforeUJ===passState.pendingUJ,'pending ledger');
 }
 const close=(key,row)=>{const a=closed.get(key)??[];a.push(row);closed.set(key,a);};
 const sameDirection=passState?.direction===motion.direction;
 const stop=finalize||motion.speedMps===0;
 for(const [key,rows] of cells){
  let previous=prior.get(key);prior.delete(key);
  for(const r of rows){
   let next={i:r.i,j:r.j,w:r.w,normalLoadN:r.normalLoadN,peakAreaM2:r.peakAreaM2,workUJ:r.workUJ};
   if(previous){
    if(sameDirection&&r.enterDistanceM<=1e-10){
     check(previous.w===r.w,'simultaneous pending contact unsupported');
     next.normalLoadN=Math.max(previous.normalLoadN,next.normalLoadN);next.peakAreaM2=Math.max(previous.peakAreaM2,next.peakAreaM2);next.workUJ+=previous.workUJ;
    }else close(key,previous);
    previous=null;
   }
   check(Number.isSafeInteger(next.workUJ)&&next.workUJ<=1e15,'pending work bound');
   if(!stop&&r.exitDistanceM>=motion.distanceM-1e-10){open.push(next);}
   else close(key,next);
  }
 }
 for(const [key,row] of prior)close(key,row);
 check(open.length<=MAX_OPEN_ROLLING_CONTACTS&&new Set(open.map(r=>`${r.i}:${r.j}`)).size===open.length,'open contact bound');
 check(Number.isSafeInteger(pendingBeforeUJ+lossUJ),'pending plus loss bound');
 const pendingAfterUJ=open.reduce((s,r)=>s+r.workUJ,0),releasedUJ=pendingBeforeUJ+allocatedUJ-pendingAfterUJ;
 check(Number.isSafeInteger(releasedUJ)&&releasedUJ>=0&&Number.isSafeInteger(pendingAfterUJ),'released work');
 const {changes,spentUJ,reads,queries,atEnvelope,unfunded}=compactContacts(closed,input.readColumn,compileColumnCompaction(input));
 const otherLossUJ=lossUJ+pendingBeforeUJ-pendingAfterUJ-spentUJ;
 check(Number.isSafeInteger(otherLossUJ)&&otherLossUJ>=0&&Number.isSafeInteger(spentUJ)&&spentUJ<=releasedUJ,'pass partition ledger');
 return {version:2,changes,rollingLossUJ:lossUJ,allocatedUJ,compactionUJ:spentUJ,otherLossUJ,pendingBeforeUJ,pendingAfterUJ,passState:{version:1,direction:motion.direction,pendingUJ:pendingAfterUJ,contacts:open},subMicrojouleLossJ,contacts:seen,cells:cells.size,closedCells:closed.size,reads,queries,atEnvelope,unfunded};
}
