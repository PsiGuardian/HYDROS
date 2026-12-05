// Reduced conservative spatial material domain. No game-specific concepts.
import {HydrosMaterials} from './materials.js';
import {partitionFraction,partitionStock} from './differentiatio.js';
import {MAX_WORK_UJ,validWorkBudget,debitWorkBudget} from './work-budget.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS SPATIAL: '+m)};
const nat=(x,m=1e12)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const vec=x=>Array.isArray(x)&&x.length===3&&Array.from(x).every(v=>num(v,-1e5,1e5));
const clone=x=>JSON.parse(JSON.stringify(x));
const sum=a=>a.reduce((s,x)=>s+x,0);
const dist=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]));
const key=r=>r.id+'@'+r.revision;
const phases=['solid','liquid','vapour'];
const total=(s)=>sum(s.grams.flat());
const L=Object.freeze({materials:64,slots:2048,actors:128,transactions:2048,maxG:1e12,energyUJ:MAX_WORK_UJ});
export const SPATIAL_LIMITS=L;
function totals(s){return s.materials.map((_,i)=>sum(s.slots.map(x=>sum(x.grams[i]))));}
function columnVolume(solid,liquid,porosity){const matrix=solid/(1-porosity),pore=matrix-solid;return matrix+Math.max(0,liquid-pore);}
// Local observation of the same reduced column geometry, without a domain audit.
export function observeColumnGeometry({solidM3,liquidM3,porosity,areaM2}={}){
 req(num(solidM3,0,1e6)&&num(liquidM3,0,1e6)&&num(porosity,0,.9)&&num(areaM2,1e-6,1e6),'column geometry');
 const volumeM3=columnVolume(solidM3,liquidM3,porosity),poreM3=solidM3/(1-porosity)-solidM3;
 return {volumeM3,heightM:volumeM3/areaM2,saturation:poreM3?Math.min(1,liquidM3/poreM3):null,excessLiquidM3:Math.max(0,liquidM3-poreM3)};
}
function props(s,x){
 let solid=0,liquid=0,mass=0,cp=0,unknown=false;
 for(let i=0;i<s.materials.length;i++){const m=s.materials[i],g=x.grams[i];mass+=sum(g);solid+=g[0]/1000/m.density;liquid+=g[1]/1000/m.density;if(sum(g)&&m.heatCapacity===null)unknown=true;else cp+=sum(g)/1000*(m.heatCapacity??0);}
 const matrix=solid/(1-x.porosity),pore=matrix-solid,volume=columnVolume(solid,liquid,x.porosity);
 return {massG:mass,solidM3:solid,liquidM3:liquid,volumeM3:volume,bulkDensityKgM3:volume?sum(x.grams.map(g=>g[0]+g[1]))/1000/volume:null,saturation:pore?Math.min(1,liquid/pore):null,heatCapacityJK:unknown?null:cp,heightM:volume/x.areaM2,excessLiquidM3:Math.max(0,liquid-pore)};
}
function audit(s){
 req(s?.version===1&&nat(s.revision,L.transactions)&&Array.isArray(s.journal)&&s.journal.length===s.revision,'revision');
 req(Array.isArray(s.materials)&&s.materials.length>0&&Array.isArray(s.slots)&&Array.isArray(s.actors)&&Array.isArray(s.initialG)&&s.initialG.length===s.materials.length,'state schema');
 req(s.materials.length<=L.materials&&s.slots.length<=L.slots&&s.actors.length<=L.actors,'limits');
 req(s.materials.every(m=>m&&id(m.ref?.id)&&nat(m.ref.revision,4096)&&m.ref.revision>0&&num(m.density,1,1e6)&&(m.heatCapacity===null||num(m.heatCapacity,1e-12,1e15))&&(m.youngPa===null||num(m.youngPa,1e-12,1e15))&&(m.rupturePa===null||num(m.rupturePa,0,1e15))&&(m.latentUJPerG===null||nat(m.latentUJPerG,1e12)&&m.latentUJPerG>0))&&new Set(s.materials.map(m=>key(m.ref))).size===s.materials.length,'material schema');
 req(num(s.gravityMps2,0,100)&&nat(s.handlingUJPerG,1e9)&&nat(s.excavationUJPerG,1e9)&&nat(s.compactionPa,1e9),'policy');
 req(new Set(s.slots.map(x=>x.id)).size===s.slots.length&&new Set(s.actors.map(x=>x.id)).size===s.actors.length,'duplicate identity');
 req(s.journal.every((x,i)=>x&&id(x.id)&&typeof x.command==='string'&&x.command.length<=4096&&x.receipt?.id===x.id&&x.receipt.revision===i+1)&&new Set(s.journal.map(x=>x.id)).size===s.journal.length,'journal');
 for(const x of s.slots){req(id(x.id)&&vec(x.positionM)&&['bed','vessel','bulk','gas'].includes(x.kind)&&num(x.areaM2,1e-6,1e6)&&num(x.capacityM3,0,1e6)&&num(x.porosity,0,.9),'slot schema');req(Array.isArray(x.grams)&&x.grams.length===s.materials.length&&Array.from(x.grams).every(g=>Array.isArray(g)&&g.length===3&&Array.from(g).every(v=>nat(v,L.maxG)))&&nat(total(x),L.maxG),'slot mass');req(x.kind!=='gas'||x.grams.every(g=>!g[0]&&!g[1]),'gas only');req(props(s,x).volumeM3<=x.capacityM3+1e-12,'capacity');req(x.grams.every((g,i)=>g[2]===0||x.kind==='gas'&&s.materials[i].latentUJPerG!==null),'vapour destination');}
 const t=totals(s);req(t.every((n,i)=>nat(n,L.maxG)&&n===s.initialG[i]),'constituent balance');
 req(s.actors.every(a=>id(a.id)&&vec(a.positionM)&&num(a.reachM,0,100)&&num(a.forceN,0,1e8)&&validWorkBudget(a))&&Number.isSafeInteger(sum(s.actors.map(a=>a.initialWorkUJ))),'work budget');
 req(nat(s.heatUJ,L.energyUJ)&&nat(s.latentUJ,L.energyUJ)&&nat(s.initialHeatUJ,L.energyUJ)&&s.heatUJ+s.latentUJ===s.initialHeatUJ,'latent balance');
 const latent=sum(s.slots.flatMap(x=>x.grams.map((g,i)=>g[2]*(s.materials[i].latentUJPerG??0))));req(latent===s.latentUJ,'latent witness');
 return {revision:s.revision,constituentG:t,workRemainingUJ:sum(s.actors.map(x=>x.workUJ)),workSpentUJ:sum(s.actors.map(x=>x.spentUJ)),heatUJ:s.heatUJ,latentUJ:s.latentUJ};
}
function slot(s,i){const x=s.slots.find(x=>x.id===i);req(x,'unknown slot');return x;}
function actor(s,i){const x=s.actors.find(x=>x.id===i);req(x,'unknown actor');return x;}
function access(a,...xs){req(xs.every(x=>dist(a.positionM,x.positionM)<=a.reachM),'reach');}
function debit(a,n){req(debitWorkBudget(a,n),'work budget');}
function component(s,i){req(Number.isInteger(i)&&i>=0&&i<s.materials.length,'constituent');return s.materials[i];}
function moveMass(s,from,to,i,p,n){
 req(from!==to&&nat(n,L.maxG)&&n>0&&phases.includes(p),'transfer');component(s,i);const k=phases.indexOf(p);
 req(from.grams[i][k]>=n,'stock');from.grams[i][k]-=n;to.grams[i][k]+=n;
}
export function createSpatialMatter(config){
 req(config&&Array.isArray(config.materials)&&config.materials.length>0&&config.materials.length<=L.materials&&Array.isArray(config.slots)&&config.slots.length<=L.slots&&Array.isArray(config.actors)&&config.actors.length<=L.actors,'config');
 const registry=HydrosMaterials.restore(config.registry);
 const materials=Array.from(config.materials,m=>{const d=registry.get(m.ref),p=registry.evaluate(m.ref).properties;req(d.kind==='substance'&&p.density&&num(p.density.value,1,1e6),'substance density');
 req(m.latentUJPerG===null||nat(m.latentUJPerG,1e12)&&m.latentUJPerG>0,'latent law');
 return {ref:clone(m.ref),density:p.density.value,heatCapacity:p.heatCapacity?.value??null,youngPa:p.young?.value??null,rupturePa:p.ruptureStress?.value??null,latentUJPerG:m.latentUJPerG};});
 req(new Set(materials.map(m=>key(m.ref))).size===materials.length,'duplicate constituent');
 const slots=Array.from(config.slots,x=>{req(id(x.id)&&vec(x.positionM)&&['bed','vessel','bulk','gas'].includes(x.kind)&&num(x.areaM2,1e-6,1e6)&&num(x.capacityM3,0,1e6)&&num(x.porosity,0,.9)&&Array.isArray(x.grams)&&x.grams.length===materials.length,'slot');
 const grams=Array.from(x.grams,g=>{req(Array.isArray(g)&&g.length===3&&Array.from(g).every(v=>nat(v,L.maxG)),'grams');return g.slice();});
 req(x.kind!=='gas'||grams.every(g=>!g[0]&&!g[1]),'gas only');return {id:x.id,kind:x.kind,positionM:x.positionM.slice(),areaM2:x.areaM2,capacityM3:x.capacityM3,porosity:x.porosity,grams};});
 const actors=Array.from(config.actors,a=>{req(id(a.id)&&vec(a.positionM)&&num(a.reachM,0,100)&&num(a.forceN,0,1e8)&&nat(a.workUJ,L.energyUJ),'actor');return {...a,positionM:a.positionM.slice(),initialWorkUJ:a.workUJ,spentUJ:0};});
 req(new Set(slots.map(x=>x.id)).size===slots.length&&new Set(actors.map(x=>x.id)).size===actors.length,'duplicate identity');
 req(nat(config.heatUJ,L.energyUJ)&&num(config.gravityMps2,0,100)&&nat(config.handlingUJPerG,1e9)&&nat(config.excavationUJPerG,1e9)&&nat(config.compactionPa,1e9),'policy');
 const s={version:1,revision:0,materials,slots,actors,gravityMps2:config.gravityMps2,handlingUJPerG:config.handlingUJPerG,excavationUJPerG:config.excavationUJPerG,compactionPa:config.compactionPa,heatUJ:config.heatUJ,latentUJ:sum(slots.flatMap(x=>x.grams.map((g,i)=>g[2]*(materials[i].latentUJPerG??0)))),journal:[]};
 s.initialHeatUJ=s.heatUJ+s.latentUJ;s.initialG=totals(s);req(nat(s.initialHeatUJ,L.energyUJ),'heat bounds');audit(s);return s;
}
export function observeSpatialMatter(state,slotId){audit(state);return props(state,slot(state,slotId));}
function workFor(s,a,from,to,massG,extra=0){req(massG/1000*s.gravityMps2<=a.forceN,'load');const lift=Math.max(0,to.positionM[1]-from.positionM[1]);const work=Math.ceil(massG/1000*s.gravityMps2*lift*1e6)+massG*s.handlingUJPerG+extra;debit(a,work);return work;}
const compactionWork=(pressurePa,before,after)=>Math.ceil(pressurePa*Math.max(0,before-after)*1e6);
export function stepSpatialMatter(state,command){
 audit(state);req(command&&id(command.id)&&typeof command.kind==='string','command');
 const encoded=JSON.stringify(command);req(encoded.length<=4096,'command size');
 const prior=state.journal.find(x=>x.id===command.id);if(prior){req(prior.command===encoded,'transaction conflict');return {state:clone(state),receipt:clone(prior.receipt),retry:true};}
 req(command.expectedRevision===state.revision&&state.revision<L.transactions,'revision conflict');
 const s=clone(state);let receipt={id:command.id,kind:command.kind,revision:s.revision+1};
 const op=command.kind;
 if(op==='split-bulk'||op==='merge-bulk'){
  const a=actor(s,command.actor),x=slot(s,command.slot),other=command.otherId;
  req(id(other)&&other!==x.id&&x.kind==='bulk'&&x.porosity===0&&x.grams.every(g=>!g[2])&&total(x)>0,'bulk repartition');
  const midpoint=(p,q)=>p.map((v,i)=>(v+q[i])/2),same=(p,q)=>dist(p,q)<=1e-10;
  if(command.partitionRatio!==undefined){
   const ratio=command.partitionRatio,f=partitionFraction(ratio),weighted=(p,q)=>p.map((v,i)=>v*f+q[i]*(1-f)),near=(a,b)=>Math.abs(a-b)<=1e-10*Math.max(1,Math.abs(a),Math.abs(b));
   if(op==='split-bulk'){
    req(!s.slots.some(y=>y.id===other)&&vec(command.positionM)&&vec(command.otherPositionM)&&same(weighted(command.positionM,command.otherPositionM),x.positionM)&&dist(command.positionM,command.otherPositionM)<=100,'asymmetric bulk partition');
    access(a,x,{positionM:command.positionM},{positionM:command.otherPositionM});
    const [left,right]=partitionStock(x.grams,ratio),area=x.areaM2,cap=x.capacityM3;
    req(sum(left.flat())>0&&sum(right.flat())>0,'nonempty children');
    x.grams=left;x.positionM=command.positionM.slice();x.areaM2=area*f;x.capacityM3=cap*f;
    s.slots.push({...clone(x),id:other,positionM:command.otherPositionM.slice(),grams:right,areaM2:area-x.areaM2,capacityM3:cap-x.capacityM3});
   }else{
    const y=slot(s,other);
    req(y.kind==='bulk'&&y.porosity===0&&y.grams.every(g=>!g[2])&&total(y)>0,'asymmetric bulk merge');
    const grams=x.grams.map((g,i)=>g.map((n,j)=>n+y.grams[i][j])),[left,right]=partitionStock(grams,ratio),area=x.areaM2+y.areaM2,cap=x.capacityM3+y.capacityM3;
    req(JSON.stringify(left)===JSON.stringify(x.grams)&&JSON.stringify(right)===JSON.stringify(y.grams)&&near(x.areaM2,area*f)&&near(x.capacityM3,cap*f),'homogeneous sibling stocks');
    access(a,x,y);x.positionM=weighted(x.positionM,y.positionM);x.grams=grams;x.areaM2=area;x.capacityM3=cap;s.slots=s.slots.filter(q=>q.id!==other);
   }
   receipt={...receipt,slot:x.id,otherId:other,workUJ:0,partitionRatio:clone(ratio),model:'ideal conservative rational bulk repartition'};
  }else if(op==='split-bulk'){
   req(!s.slots.some(y=>y.id===other)&&vec(command.positionM)&&vec(command.otherPositionM)&&same(midpoint(command.positionM,command.otherPositionM),x.positionM)&&dist(command.positionM,command.otherPositionM)<=100&&x.grams.every(g=>g.every(n=>n%2===0)),'equal bulk partition');
   access(a,x,{positionM:command.positionM},{positionM:command.otherPositionM});
   const half=x.grams.map(g=>g.map(n=>n/2));x.grams=half;x.positionM=command.positionM.slice();x.areaM2/=2;x.capacityM3/=2;
   s.slots.push({...clone(x),id:other,positionM:command.otherPositionM.slice()});
  }else{
   const y=slot(s,other);req(y.kind==='bulk'&&y.porosity===0&&JSON.stringify(x.grams)===JSON.stringify(y.grams)&&x.areaM2===y.areaM2&&x.capacityM3===y.capacityM3,'equal bulk merge');access(a,x,y);x.positionM=midpoint(x.positionM,y.positionM);x.grams=x.grams.map(g=>g.map(n=>n*2));x.areaM2+=y.areaM2;x.capacityM3+=y.capacityM3;s.slots=s.slots.filter(q=>q.id!==other);
  }
  if(command.partitionRatio===undefined)receipt={...receipt,slot:x.id,otherId:other,workUJ:0,model:'ideal conservative equal bulk repartition'};
 }else if(op==='transfer'||op==='excavate'||op==='mix'||op==='deposit'||op==='separate'){
  const a=actor(s,command.actor),from=slot(s,command.from),to=slot(s,command.to);access(a,from,to);
  req(command.phase!=='vapour'&&to.kind!=='gas'&&from.kind!=='gas','condensed transfer');
  if(op==='excavate')req(from.kind==='bed'&&command.phase==='solid','excavation source');
  if(op==='deposit')req(to.kind==='bed'||to.kind==='bulk','deposit destination');
  const g=command.grams;req(nat(g,L.maxG)&&g>0,'grams');const w=workFor(s,a,from,to,g,op==='excavate'?g*s.excavationUJPerG:0);
  moveMass(s,from,to,command.constituent,command.phase,g);receipt={...receipt,from:from.id,to:to.id,grams:g,workUJ:w};
  }else if(op==='transfer-mixture'){
  const a=actor(s,command.actor),from=slot(s,command.from),to=slot(s,command.to);access(a,from,to);
  req(from!==to&&from.kind!=='gas'&&to.kind!=='gas'&&nat(command.grams,L.maxG)&&command.grams>0,'mixture transfer');
  const amounts=from.grams.flatMap((g,i)=>[0,1].map(k=>({i,k,g:g[k]}))),available=sum(amounts.map(x=>x.g));
  req(command.grams<=available,'stock');const den=BigInt(available),target=BigInt(command.grams);
  const parts=amounts.map(x=>{const n=BigInt(x.g)*target;return {...x,n:Number(n/den),r:n%den};});
  const remaining=command.grams-sum(parts.map(x=>x.n));
  const order=parts.slice().sort((a,b)=>a.r>b.r?-1:a.r<b.r?1:a.i-b.i||a.k-b.k);
  for(let i=0;i<remaining;i++)order[i].n++;
  const w=workFor(s,a,from,to,command.grams);
  for(const p of parts)if(p.n)moveMass(s,from,to,p.i,phases[p.k],p.n);
  receipt={...receipt,from:from.id,to:to.id,grams:command.grams,workUJ:w,parts:parts.filter(p=>p.n).map(p=>({constituent:p.i,phase:phases[p.k],grams:p.n}))};
 }else if(op==='compact'){
  const a=actor(s,command.actor),x=slot(s,command.slot);access(a,x);req(num(command.porosity,0,x.porosity)&&x.kind!=='gas','compaction');
  const before=props(s,x).volumeM3;x.porosity=command.porosity;const after=props(s,x).volumeM3;
  req(s.compactionPa*x.areaM2<=a.forceN,'compression force');const w=compactionWork(s.compactionPa,before,after);debit(a,w);receipt={...receipt,volumeBeforeM3:before,volumeAfterM3:after,workUJ:w};
 }else if(op==='flow'){
  const from=slot(s,command.from),to=slot(s,command.to),m=component(s,command.constituent);req(from!==to&&from.kind!=='gas'&&to.kind!=='gas'&&from.grams.every((g,i)=>!g[0]&&!g[2]&&(i===command.constituent||!g[1]))&&to.grams.every((g,i)=>!g[0]&&!g[2]&&(i===command.constituent||!g[1]))&&num(command.conductanceM2ps,0,1e4)&&num(command.durationS,1e-6,100),'flow');
  // Quasi-static head relaxation. Equal area and pure free liquid are not assumed for beds.
  const a=props(s,from),b=props(s,to),head=from.positionM[1]+a.heightM-to.positionM[1]-b.heightM;
  const maxVol=s.gravityMps2===0?0:Math.min(a.excessLiquidM3,Math.max(0,to.capacityM3-b.volumeM3),Math.max(0,head)/(1/from.areaM2+1/to.areaM2),Math.max(0,head)*command.conductanceM2ps*command.durationS);
  const g=Math.min(from.grams[command.constituent][1],Math.floor(maxVol*m.density*1000));if(g>0)moveMass(s,from,to,command.constituent,'liquid',g);
  receipt={...receipt,from:from.id,to:to.id,headM:head,grams:g,gravityPotentialLossEstimateJ:g/1000*s.gravityMps2*Math.max(0,head)};
  }else if(op==='infiltrate'){
  const from=slot(s,command.from),to=slot(s,command.to),m=component(s,command.constituent);
  req(from!==to&&from.kind==='vessel'&&to.kind==='bed'&&from.grams.every((g,i)=>!g[0]&&!g[2]&&(i===command.constituent||!g[1])),'infiltration domains');
  req(num(command.permeabilityM2,0,1)&&num(command.viscosityPaS,1e-9,1e6)&&num(command.areaM2,1e-8,Math.min(from.areaM2,to.areaM2))&&num(command.pathLengthM,1e-5,1e4)&&num(command.durationS,1e-6,100),'infiltration parameters');
  const a=props(s,from),b=props(s,to);
  const head=Math.max(0,from.positionM[1]+a.heightM-to.positionM[1]);
  const pore=Math.max(0,b.solidM3*to.porosity/(1-to.porosity)-b.liquidM3);
  const rate=command.permeabilityM2*command.areaM2*m.density*s.gravityMps2*head/(command.viscosityPaS*command.pathLengthM);
  const volume=Math.min(a.liquidM3,pore,rate*command.durationS);
  const g=Math.min(from.grams[command.constituent][1],Math.floor(volume*m.density*1000));
  if(g>0)moveMass(s,from,to,command.constituent,'liquid',g);
  receipt={...receipt,grams:g,headM:head,nominalRateM3ps:rate,remainingPoreM3:Math.max(0,pore-g/1000/m.density)};
 }else if(op==='phase'){
  const from=slot(s,command.from),to=slot(s,command.to),i=command.constituent,m=component(s,i),g=command.grams;
  req(from!==to&&m.latentUJPerG!==null&&nat(g,L.maxG)&&g>0&&typeof command.evaporate==='boolean','phase');
  const k=command.evaporate?1:2,j=command.evaporate?2:1,energy=g*m.latentUJPerG;
  req(nat(energy,L.energyUJ)&&from.grams[i][k]>=g&&dist(from.positionM,to.positionM)<=.01,'phase locality or stock');
  req(command.evaporate?to.kind==='gas'&&from.kind!=='gas':from.kind==='gas'&&to.kind!=='gas','phase slots');
  req(!command.evaporate||s.heatUJ>=energy,'latent heat budget');
  from.grams[i][k]-=g;to.grams[i][j]+=g;s.heatUJ+=command.evaporate?-energy:energy;s.latentUJ+=command.evaporate?energy:-energy;
  receipt={...receipt,grams:g,latentTransferUJ:command.evaporate?energy:-energy};
 }else throw new RangeError('HYDROS SPATIAL: unsupported operation');
 req(s.slots.every(x=>x.kind!=='gas'||x.grams.every(g=>!g[0]&&!g[1])),'gas only');
 s.revision++;s.journal.push({id:command.id,command:encoded,receipt});audit(s);return {state:s,receipt:clone(receipt),retry:false};
}
export function auditSpatialMatter(s){return audit(s);}
export const spatialMatterPort=Object.freeze({version:1,create:createSpatialMatter,step:stepSpatialMatter,observe:observeSpatialMatter,audit:auditSpatialMatter});

// Explicit illustrative constitutive model; no inference from constituent names.
export function evaluateMixtureBond(state,slotId,law){
 audit(state);const x=slot(state,slotId),p=props(state,x);
 req(law&&num(law.dryFactor,0,1)&&num(law.peakFactor,law.dryFactor,1)&&num(law.wetFactor,0,law.peakFactor)&&num(law.peakSaturation,.001,.999),'bond law');
 req(x.kind==='bulk'&&p.solidM3>0&&p.volumeM3>0,'bond material');
 let young=0,strength=0;for(let i=0;i<state.materials.length;i++){const g=x.grams[i][0];if(!g)continue;const m=state.materials[i];req(num(m.youngPa,1e-12,1e15)&&num(m.rupturePa,0,1e15),'missing constitutive data');const w=g/1000/m.density/p.solidM3;young+=w*m.youngPa;strength+=w*m.rupturePa;}
 const saturation=p.saturation??(p.liquidM3>0?1:0);
 const factor=saturation<=law.peakSaturation?law.dryFactor+(law.peakFactor-law.dryFactor)*saturation/law.peakSaturation:law.peakFactor+(law.wetFactor-law.peakFactor)*(saturation-law.peakSaturation)/(1-law.peakSaturation);
 const solidFraction=p.solidM3/p.volumeM3;
 return {model:'explicit-volume-weighted-moisture-envelope-v1',saturation,solidFraction,youngPa:young*factor*solidFraction,cohesionPa:strength*factor*solidFraction,volumeM3:p.volumeM3};
}

// Batch read-only observation, one audit for the whole material domain.
export function observeSpatialSlots(state){audit(state);return state.slots.map(x=>({id:x.id,kind:x.kind,positionM:x.positionM.slice(),areaM2:x.areaM2,capacityM3:x.capacityM3,porosity:x.porosity,materialStocks:state.materials.map((m,i)=>({ref:clone(m.ref),solidG:x.grams[i][0],liquidG:x.grams[i][1],vapourG:x.grams[i][2]})).filter(g=>g.solidG||g.liquidG||g.vapourG),...props(state,x),geometryModel:x.kind==='gas'?'gas-volume-not-modeled':'reduced-column-volume'}));}

// A supplied constitutive envelope for full-area, drained column loading.
// This query generates an existing compact command; it has no state authority.
export function planUniformCompaction(s,{id:commandId,actor:actorId,slot:slotId,normalLoadN,availableWorkUJ,law}={}){
 audit(s);req(id(commandId)&&!s.journal.some(r=>r.id===commandId)&&s.revision<L.transactions,'new load event');
 const a=actor(s,actorId),x=slot(s,slotId);access(a,x);
 req(x.kind==='bed'&&num(normalLoadN,0,a.forceN)&&nat(availableWorkUJ,L.energyUJ),'uniform load');
 const before=props(s,x);
 const plan=planColumnCompaction({solidM3:before.solidM3,liquidM3:before.liquidM3,porosity:x.porosity,areaM2:x.areaM2,normalLoadN,availableWorkUJ:Math.min(availableWorkUJ,a.workUJ),compactionPa:s.compactionPa,law});
 return plan.accepted?{...plan,command:{id:commandId,kind:'compact',actor:actorId,slot:slotId,porosity:plan.porosityAfter,expectedRevision:s.revision}}:plan;
}

// Same native constitutive envelope, with no actor, journal or world scan.
// Volumes belong to the caller's validated material column; this is a query.
export function planColumnCompaction({law,compactionPa,...column}={}){
 return compileColumnCompaction({law,compactionPa})(column);
}

// Validate the immutable constitutive policy once for a batch of local columns.
// This closure owns no physical state. A policy change requires recompilation.
export function compileColumnCompaction({law,compactionPa}={}){
 req(nat(compactionPa,1e9),'column load');
 req(Array.isArray(law)&&law.length>=2&&law.length<=64&&Array.from(law).every((p,i)=>p&&num(p.pressurePa,0,1e9)&&num(p.porosity,0,.9)&&(!i||p.pressurePa>law[i-1].pressurePa&&p.porosity<=law[i-1].porosity)),'load-porosity law');
 const points=law.map(p=>({pressurePa:p.pressurePa,porosity:p.porosity}));
 return ({solidM3,liquidM3,porosity,areaM2,normalLoadN,availableWorkUJ}={})=>{
 req(num(solidM3,0,1e6)&&num(liquidM3,0,1e6)&&num(porosity,0,.9)&&num(areaM2,1e-6,1e6)&&num(normalLoadN,0,1e8)&&nat(availableWorkUJ,L.energyUJ),'column load');
 const pressurePa=normalLoadN/areaM2,before={solidM3,liquidM3,volumeM3:columnVolume(solidM3,liquidM3,porosity)},budgetUJ=availableWorkUJ;
 const result={pressurePa,budgetUJ,porosityBefore:porosity,volumeBeforeM3:before.volumeM3};
 const refuse=reason=>({...result,accepted:false,reason});
 if(!normalLoadN||compactionPa<=0||normalLoadN<compactionPa*areaM2||pressurePa<points[0].pressurePa)return refuse('insufficient-pressure');
 if(before.solidM3<=0)return refuse('no-solid-matrix');
 if(!budgetUJ)return refuse('insufficient-work');
 let target=points.at(-1).porosity;
 // Binary search the monotone pressure knots, including the first endpoint.
 if(pressurePa<=points.at(-1).pressurePa){let lo=1,hi=points.length-1;while(lo<hi){const mid=(lo+hi)>>>1;if(pressurePa<=points[mid].pressurePa)hi=mid;else lo=mid+1;}const a=points[lo-1],b=points[lo],t=(pressurePa-a.pressurePa)/(b.pressurePa-a.pressurePa);target=a.porosity+t*(b.porosity-a.porosity);}
 const waterFloor=before.liquidM3/(before.solidM3+before.liquidM3);
 if(waterFloor>=porosity-1e-12)return refuse('saturated-or-excess-liquid');
 target=Math.max(target,waterFloor);
 if(target>=porosity-1e-12)return refuse('at-envelope');
 const volume=p=>columnVolume(solidM3,liquidM3,p);
 const work=p=>compactionWork(compactionPa,before.volumeM3,volume(p));
 if(work(target)>budgetUJ){
  // In the admitted drained domain V=S/(1-p). Invert the work bound;
  // use the actual shared volume/work functions as the final authority.
  const desired=before.volumeM3-budgetUJ/(compactionPa*1e6);
  let candidate=Math.max(target,Math.min(porosity,1-solidM3/desired));
  if(work(candidate)>budgetUJ)candidate=Math.min(porosity,candidate+8*Number.EPSILON);
  if(Number.isFinite(candidate)&&work(candidate)<=budgetUJ&&porosity-candidate>1e-12)target=candidate;
  else{let lo=target,hi=porosity;for(let i=0;i<48;i++){const mid=(lo+hi)/2;if(work(mid)>budgetUJ)lo=mid;else hi=mid;}target=hi;}
 }
 const workUJ=work(target);
 if(porosity-target<=1e-12||workUJ<=0||workUJ>budgetUJ)return refuse('insufficient-work');
 return {...result,accepted:true,porosityAfter:target,volumeAfterM3:volume(target),workUJ,model:'uniform drained column; supplied pressure-porosity envelope and finite work'};
 };
}
