// Versioned, read-only physical observations for any external representation.
import {physicalWorldPort} from './physical-world.js';
import {observeSpatialSlots} from './spatial-matter.js';
import {orientedCandidates,rigidManifold,rigidInertia} from './rigid-contact.js';
import {assertAnatomicalCirculation,stepAnatomicalCirculationObserved} from './circulation.js';
import {assertRhythmos,stepRhythmosObserved} from './rhythmos.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS OBSERVATION: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const sum=a=>a.reduce((s,x)=>s+x,0);
const norm=a=>Math.hypot(...a);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const order=(a,b)=>a<b?-1:a>b?1:0;
const sorted=xs=>xs.sort((a,b)=>order(a.id,b.id));
const unavailable=reason=>({status:'unavailable',reason});
function connected(bodies,links){
 const parent=new Map(bodies.map(b=>[b.id,b.id]));
 function root(i){while(parent.get(i)!==i)i=parent.get(i);return i;}
 for(const l of links){if(l.broken)continue;const a=root(l.a),b=root(l.b);if(a!==b)parent.set(b,a);}
 const groups=new Map();for(const b of bodies){const r=root(b.id);if(!groups.has(r))groups.set(r,[]);groups.get(r).push(b.id);}
 return [...groups.values()].filter(g=>g.length>1).map(ids=>ids.sort(order)).sort((a,b)=>order(a[0],b[0])).map(bodyIds=>({bodyIds,linkIds:links.filter(l=>!l.broken&&bodyIds.includes(l.a)&&bodyIds.includes(l.b)).map(l=>l.id).sort(order),model:'connected-active-axial-links',rigidAssembly:false}));
}
export function observePhysicalWorld(state,{includeContacts=true,maxContactPoints=4096}={}){
 req(typeof includeContacts==='boolean'&&Number.isInteger(maxContactPoints)&&maxContactPoints>=1&&maxContactPoints<=4096,'options');
 const audit=physicalWorldPort.audit(state),slots=sorted(observeSpatialSlots(state.matter)),bySlot=new Map(slots.map(x=>[x.id,x]));
 const bodies=sorted(state.mechanics.bodies.map(b=>({id:b.id,materialSlotId:state.mappedIds.includes(b.id)?b.id:null,massKg:b.massKg,massAuthority:b.fixed?'external-fixed-boundary':'material-slot',fixed:b.fixed,positionM:b.positionM.slice(),orientationWXYZ:b.orientation.slice(),velocityMps:b.velocityMps.slice(),angularMomentumKgM2ps:b.angularMomentum.slice(),angularVelocityRadps:rigidInertia(b).angularRadps,shape:copy(b.shape),materialStocks:copy(bySlot.get(b.id)?.materialStocks??[])})));
 const byBody=new Map(bodies.map(b=>[b.id,b]));
 const links=sorted(state.links.map(l=>({id:l.id,a:l.a,b:l.b,broken:l.broken,model:'centre-axial-spring',anchorAWorldM:byBody.get(l.a).positionM.slice(),anchorBWorldM:byBody.get(l.b).positionM.slice(),restLengthM:l.restLengthM,currentLengthM:norm(sub(byBody.get(l.a).positionM,byBody.get(l.b).positionM)),stiffnessNpm:l.stiffnessNpm,breakForceN:l.breakForceN,materialSlotId:l.materialSlot??null,materialDepositPositionM:l.materialSlot?bySlot.get(l.materialSlot).positionM.slice():null})));
 let contacts={status:'not-requested',points:[]};
 if(includeContacts){
  const bs=state.mechanics.bodies,candidates=orientedCandidates(bs);req(candidates.pairs.length<=4096,'contact candidate cap');const points=[];
  for(const [i,j] of candidates.pairs){const a=bs[i],b=bs[j];for(const c of rigidManifold(a,b)){req(points.length<maxContactPoints,'contact observation cap');points.push({a:a.id,b:b.id,pointM:c.pointM.slice(),normalAtoB:c.normal.slice(),penetrationM:c.depthM,feature:c.feature??null});}}
  contacts={status:'available',model:'instantaneous-geometric-manifold-not-force-or-event',points};
 }
 return {schemaVersion:1,domain:'physical-world',sourceVersion:state.version,revision:state.revision,physicalTimeS:state.mechanics.timeS,gravityMps2:state.mechanics.gravityMps2.slice(),bodies,slots,links,assemblies:connected(bodies,links),contacts,actors:sorted(state.matter.actors.map(a=>({id:a.id,positionM:a.positionM.slice(),reachM:a.reachM,maxForceN:a.forceN,maxGripN:a.gripN,gripFriction:a.gripFriction,maxTorqueNm:a.torqueNm??null,workRemainingUJ:a.workUJ,carriedBodyId:null,carriedBodyStatus:'not-modeled'}))),balances:{constituents:state.matter.materials.map((m,i)=>({ref:copy(m.ref),massG:audit.constituentG[i]})),workRemainingUJ:audit.workRemainingUJ,workSpentUJ:audit.workSpentUJ,heatUJ:audit.heatUJ,latentUJ:audit.latentUJ},unavailable:{contactImpulseHistory:unavailable('physical-world-v1 does not persist per-contact impulses'),terrainMesh:unavailable('reduced column volume only'),textileTension:unavailable('no native textile solver'),articularLimits:unavailable('no native joint-angle contract'),bodyDeformation:unavailable('rigid bodies only'),globalEnergyResidual:unavailable('separate work and heat budgets; no unified energy model')}};
}
function changes(before,after){
 const a=new Map(before.map(x=>[x.id,x])),b=new Map(after.map(x=>[x.id,x]));
 return [...new Set([...a.keys(),...b.keys()])].sort(order).filter(id=>JSON.stringify(a.get(id))!==JSON.stringify(b.get(id))).map(id=>({id,before:a.get(id)??null,after:b.get(id)??null}));
}
export function stepObservedPhysicalWorld(state,command,options={}){
 // The only authority for physical mutation is the existing native transaction.
 const before=observePhysicalWorld(state,{...options,includeContacts:false});
 const out=physicalWorldPort.step(state,command);
 const after=observePhysicalWorld(out.state,options);
 const delta=out.retry?null:{fromRevision:before.revision,toRevision:after.revision,bodies:changes(before.bodies,after.bodies),slots:changes(before.slots,after.slots),links:changes(before.links,after.links),balancesBefore:before.balances,balancesAfter:after.balances};
 return {...out,observation:after,delta,observationStatus:out.retry?'retry-no-new-delta':'committed'};
}
export function observeRegionalPhysiology(graph,state){
 const total=sum(state.stocks);req(state.version===2||state.version===3,'anatomical checkpoint required');
 if(state.version===3)assertRhythmos(graph,state,total);else assertAnatomicalCirculation(graph,state,total);
 const rhythmic=state.version===3;
 return {schemaVersion:1,domain:'regional-physiology',sourceVersion:state.version,species:state.species,units:{stock:'micro-reserve-point',phase:'cycle-index-0-to-255',amplitude:'funded-model-amplitude-0-to-128',deficit:'dimensionless',position:'source-anatomical-graph-coordinate-no-SI-claim'},regions:graph.regions.map((g,i)=>({id:g.id,attachmentId:g.attachment??null,referencePosition:g.position.slice(),stockMicroReserve:state.stocks[i],deficit:state.deficit[i],phaseIndex:rhythmic?state.rhythm.phase[i]:null,contractionAmplitude:rhythmic?state.rhythm.amplitude[i]:null,paidMicroReserve:rhythmic?state.rhythm.paid[i]:null})),connections:graph.edges.map((e,index)=>({edgeIndex:index,fromRegionId:e.from,toRegionId:e.to})),totalMicroReserve:total,stress:state.stress,desync:rhythmic?state.rhythm.desync:null,lastTransport:copy(state.last),unavailable:{regionalTissueDamage:unavailable('not simulated by circulation or rhythmic reserve model'),regionalTissueRepair:unavailable('not simulated'),lesions:unavailable('not simulated'),deformation:unavailable('amplitude is not geometric strain'),volumeM3:unavailable('not simulated'),bloodFlowM3ps:unavailable('normalized reserve transfer is not SI volumetric flow'),directionalHistory:unavailable('use stepPhysiology for observed native transfer')}}; 
}
export function stepObservedPhysiology(graph,state,total){
 req(state.version===2||state.version===3,'anatomical checkpoint required');
 const out=state.version===3?stepRhythmosObserved(graph,state,total):stepAnatomicalCirculationObserved(graph,state,total);
 return {...out,observation:observeRegionalPhysiology(graph,out.state)};
}
export const physicalObservationPort=Object.freeze({version:1,world:observePhysicalWorld,stepWorld:stepObservedPhysicalWorld,physiology:observeRegionalPhysiology,stepPhysiology:stepObservedPhysiology});
