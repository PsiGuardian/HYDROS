// Opt-in sampled force/torque actuation and articulated contact constraints.
import {createConvexHybridWorld} from './hybrid-world.js';
import {stepPersistentRigidWorld,convexWorldManifold,mixedRigidInertia,checkContinuumContext} from './rigid-contact.js';
import {linearTimeOfImpact} from './linear-ccd.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS ACTUATION: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const v=x=>Array.isArray(x)&&x.length===3&&Array.from(x).every(n=>num(n,-1e8,1e8));
const id=x=>typeof x==='string'&&x.length>0&&x.length<=96;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=x=>Math.hypot(...x),copy=x=>JSON.parse(JSON.stringify(x));
function rot(q,v){const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));}
const local=(b,p)=>rot([b.orientation[0],...mul(b.orientation.slice(1),-1)],sub(p,b.positionM));
const world=(b,p)=>add(b.positionM,rot(b.orientation,p));
const kinetic=b=>.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*dot(b.angularMomentum,mixedRigidInertia(b).angularRadps);
function validate(s){
 req(s?.version===6&&Array.isArray(s.grips)&&s.grips.length<=32&&Array.isArray(s.actuators)&&s.actuators.length<=128&&num(s.timeS,0,1e9),'state');
 createConvexHybridWorld(s);const ids=new Map(s.bodies.map(b=>[b.id,b]));
 req(new Set(s.actuators.map(a=>a.body)).size===s.actuators.length,'duplicate actuator');
 for(const a of s.actuators)req(ids.has(a.body)&&!ids.get(a.body).fixed&&num(a.maxForceN,0,1e8)&&num(a.maxTorqueNm,0,1e10)&&Number.isSafeInteger(a.remainingUJ)&&a.remainingUJ>=0&&Number.isSafeInteger(a.spentUJ)&&a.spentUJ>=0&&Number.isSafeInteger(a.initialUJ)&&a.remainingUJ+a.spentUJ===a.initialUJ,'actuator ledger');
 req(new Set(s.grips.map(g=>g.id)).size===s.grips.length,'duplicate constraint');
 for(const g of s.grips){
  req(id(g.id)&&id(g.group)&&ids.has(g.a)&&ids.has(g.b)&&g.a!==g.b&&!(ids.get(g.a).fixed&&ids.get(g.b).fixed)&&['active','lost','released'].includes(g.status)&&v(g.anchorALocalM)&&v(g.anchorBLocalM)&&num(g.preloadN,0,1e8)&&num(g.friction,0,2)&&num(g.maxForceN,0,1e8)&&num(g.maxTorqueNm,0,1e10)&&num(g.releaseDistanceM,1e-5,.1),'constraint');
  if(g.axisALocal!==undefined)req(v(g.axisALocal)&&v(g.axisBLocal)&&Math.abs(norm(g.axisALocal)-1)<1e-8&&Math.abs(norm(g.axisBLocal)-1)<1e-8&&num(g.angularTorqueNm,0,1e10)&&num(g.maxAxisErrorRad,.001,.2),'hinge');
 }return ids;
}
export function validateActuatedSnapshot(s){validate(s);}
export function createActuatedWorld(config){
 const base=createConvexHybridWorld(config);req(Array.isArray(config.actuators),'actuators');
 const s={...base,version:6,grips:[],actuators:config.actuators.map(a=>({body:a.body,maxForceN:a.maxForceN,maxTorqueNm:a.maxTorqueNm,initialUJ:a.workUJ,remainingUJ:a.workUJ,spentUJ:0}))};validate(s);return copy(s);
}
export function attachActuatedConstraint(state,c){
 const ids=validate(state),a=ids.get(c?.a),b=ids.get(c?.b);
 req(a&&b&&a!==b&&id(c.id)&&c.id.length<=80&&!state.grips.some(g=>g.group===c.id||g.status==='active'&&((g.a===a.id&&g.b===b.id)||(g.b===a.id&&g.a===b.id))),'constraint identity');
 req(['grip','hinge'].includes(c.kind)&&Array.isArray(c.contactIndices)&&c.contactIndices.length>=1&&c.contactIndices.length<=4&&new Set(c.contactIndices).size===c.contactIndices.length,'contact indices');
 const points=convexWorldManifold(a,b),n=c.contactIndices.length;
 req(state.grips.length+n<=32&&c.contactIndices.every(i=>Number.isInteger(i)&&i>=0&&i<points.length&&points[i].depthM<=.0001),'confirmed contact required');
 req(num(c.maxForceN,0,1e8)&&num(c.maxTorqueNm,0,1e10)&&num(c.preloadN,0,1e8)&&num(c.friction,0,2),'limits');
 if(c.kind==='hinge')req(n===1&&v(c.axisWorld)&&Math.abs(norm(c.axisWorld)-1)<1e-8&&num(c.maxAxisErrorRad,.001,.2),'hinge axis');
 const s=copy(state);
 for(const i of c.contactIndices){const p=points[i].pointM,g={id:c.id+':'+i,group:c.id,a:a.id,b:b.id,anchorALocalM:local(a,p),anchorBLocalM:local(b,p),preloadN:c.preloadN/n,friction:c.friction,maxForceN:c.maxForceN/n,maxTorqueNm:c.maxTorqueNm/n*(c.kind==='hinge'?.5:1),releaseDistanceM:c.releaseDistanceM,status:'active',reason:null};
  if(c.kind==='hinge')Object.assign(g,{axisALocal:rot([a.orientation[0],...mul(a.orientation.slice(1),-1)],c.axisWorld),axisBLocal:rot([b.orientation[0],...mul(b.orientation.slice(1),-1)],c.axisWorld),angularTorqueNm:c.maxTorqueNm*.5,maxAxisErrorRad:c.maxAxisErrorRad});
  s.grips.push(g);
 }validate(s);return copy(s);
}
export function releaseActuatedConstraint(state,group){validate(state);const s=copy(state),gs=s.grips.filter(g=>g.group===group&&g.status==='active');req(gs.length,'active constraint');for(const g of gs){g.status='released';g.reason='command';}return s;}
export function stepActuatedWorld(state,options){return stepActuatedCore(state,options);}
export function stepActuatedCore(state,{durationS,actuationSteps=1,iterations=32,skinM=.0001,maxSteps=4096,wrenches=[],compiled=false,profile=false,islands=false,exactSleep=false,kernel='reference',jointWarm=false,residual=null,accelerator=false,continuum=false,continuumContext=null,equilibrium=null,geometryBatch=false,observeMobileReactions=false,toolFrictionPairs=[],islandIterationRequests=null}={},extension=null){
 const ids=validate(state);req(islandIterationRequests===null||(extension&&islands&&typeof islandIterationRequests==='object'&&!Array.isArray(islandIterationRequests)&&Object.entries(islandIterationRequests).every(([id,n])=>ids.has(id)&&!ids.get(id).fixed&&Number.isInteger(n)&&n>=1&&n<=iterations)),'island iteration requests');req(typeof observeMobileReactions==='boolean'&&(!observeMobileReactions||extension),'mobile reaction options');req(Array.isArray(toolFrictionPairs)&&toolFrictionPairs.length<=16&&(!toolFrictionPairs.length||extension)&&toolFrictionPairs.every(p=>p&&p.toolBodyId!==p.workpieceBodyId&&ids.has(p.toolBodyId)&&ids.has(p.workpieceBodyId)),'tool friction options');req(typeof geometryBatch==='boolean'&&(!geometryBatch||continuum),'geometry batch options');req(equilibrium===null||(extension&&(equilibrium.cacheKinetic===undefined||typeof equilibrium.cacheKinetic==='boolean')&&(!equilibrium.cacheKinetic||kernel.startsWith('nucleus'))&&((equilibrium.relaxationS===undefined&&num(equilibrium.gain,.001,1))||(equilibrium.gain===undefined&&num(equilibrium.relaxationS,.001,100)))&&num(equilibrium.maxLinearMps,.001,10)&&num(equilibrium.maxAngularRadps,.001,100)&&(!islands||(state.populationProfile==='scala-v1'&&!exactSleep))&&!jointWarm&&!residual&&(kernel!=='nucleus-parallel'||state.populationProfile==='scala-v1')),'equilibrium options');checkContinuumContext(continuumContext);req(continuumContext===null||continuum,'continuum context requires continuum');req(typeof continuum==='boolean'&&(!continuum||accelerator),'continuum options');req(typeof accelerator==='boolean'&&(!accelerator||kernel.startsWith('nucleus')),'accelerator options');req(typeof jointWarm==='boolean'&&(!residual||(islands&&Number.isInteger(residual.minIterations)&&residual.minIterations>=1&&residual.minIterations<=iterations&&num(residual.linearMps,0,1)&&num(residual.angularRadps,0,1)&&num(residual.frictionImpulseNs,0,1))),'residual options');req(typeof compiled==='boolean'&&typeof profile==='boolean'&&typeof islands==='boolean'&&typeof exactSleep==='boolean'&&(!exactSleep||islands)&&['reference','scalar','wasm','nucleus','nucleus-block','nucleus-wasm','nucleus-simd','nucleus-parallel'].includes(kernel)&&(!kernel.startsWith('nucleus')||(!islands&&!exactSleep&&!jointWarm&&!residual)),'execution mode');req(num(durationS,1e-6,1)&&Number.isInteger(actuationSteps)&&actuationSteps>=1&&actuationSteps<=128&&durationS/actuationSteps>=1e-6&&num(skinM,1e-6,.001)&&Number.isInteger(maxSteps)&&maxSteps>=1&&maxSteps<=4096,'options');
 req(Array.isArray(wrenches)&&wrenches.length<=128&&new Set(wrenches.map(x=>x.body)).size===wrenches.length,'wrenches');
 for(const c of wrenches){const a=state.actuators.find(a=>a.body===c.body);req(a&&ids.has(c.body)&&v(c.forceN)&&v(c.torqueNm)&&norm(c.forceN)<=a.maxForceN&&norm(c.torqueNm)<=a.maxTorqueNm,'wrench capacity');}
 let s=copy(state),work=0,workUJ=0,externalChangeJ=0,exportedWorkJ=0,freeDriftJ=0,impulseChangeJ=0,projectionChangeJ=0,first=null,last=null;
 const h=durationS/actuationSteps,receipts=[],constraints=[],execution=[],jointWarmCache=jointWarm?new Map():null;
 for(let k=0;k<actuationSteps;k++){
  let change=0;if(extension){const kick=extension.kick(s,h,k);change+=kick.changeJ;workUJ+=kick.workUJ;req(Number.isSafeInteger(workUJ),'work sum');exportedWorkJ+=kick.exportedWorkJ;receipts.push(...kick.receipts);}
  for(const c of wrenches){
   const a=s.actuators.find(x=>x.body===c.body),i=s.bodies.findIndex(x=>x.id===c.body),b=s.bodies[i];
   const next={...b,velocityMps:add(b.velocityMps,mul(c.forceN,h/b.massKg)),angularMomentum:add(b.angularMomentum,mul(c.torqueNm,h))};
   const delta=kinetic(next)-kinetic(b),debit=Math.ceil(Math.max(0,delta)*1e6);req(Number.isSafeInteger(debit)&&debit<=a.remainingUJ,'work budget');
   a.remainingUJ-=debit;a.spentUJ+=debit;workUJ+=debit;req(Number.isSafeInteger(workUJ),'work sum');change+=delta;exportedWorkJ+=Math.max(0,-delta);s.bodies[i]=next;
   receipts.push({substep:k,body:b.id,impulseNs:mul(c.forceN,h),angularImpulseKgM2ps:mul(c.torqueNm,h),kineticChangeJ:delta,workUJ:debit});
  }
  const o=stepPersistentRigidWorld({...s,version:2},{durationS:h,iterations},{skinM,maxSteps,query:linearTimeOfImpact,convex:true,grips:s.grips,broadphase:true,articulated:true,compiled,profile,islands,exactSleep,kernel,jointWarmCache,residual,accelerator,continuum,continuumContext,equilibrium,geometryBatch,...(extension?{joints:extension.joints,bodyIndices:extension.bodyIndices,observeReactions:true,observeMobileReactions,toolFrictionPairs,islandIterationRequests}:{})});
  if(compiled||profile||islands||kernel!=='reference'||jointWarm||residual)execution.push({substep:k,actualSteps:o.report.actualSteps,work:o.report.work,...(o.report.sweptTailRepartitions?{sweptTailRepartitions:o.report.sweptTailRepartitions}:{}),...(compiled||kernel!=='reference'?{compilation:o.report.compilation}:{}),...(profile?{profile:o.report.profile}:{}),...(islands?{islands:o.report.islands}:{}),...(jointWarm?{jointWarm:o.report.jointWarm}:{}),...(residual?{residual:o.report.residual}:{}),...(kernel.startsWith('nucleus')?{nucleus:o.report.nucleus}:{}) ,...(accelerator?{accelerator:o.report.accelerator}:{})});
  if(equilibrium)for(const q of o.report.equilibrium){const owner=s.actuators.find(x=>x.body===q.ownerBody),debit=Math.ceil(q.positiveJ*1e6);req(owner&&Number.isSafeInteger(debit)&&debit>=0&&debit<=owner.remainingUJ,'equilibrium work budget: '+q.jointId);owner.remainingUJ-=debit;owner.spentUJ+=debit;workUJ+=debit;req(Number.isSafeInteger(workUJ),'work sum');receipts.push({...q,body:q.ownerBody,substep:k,kind:'equilibrium',workUJ:debit,mechanicalWorkUJ:debit});}
  if(first===null)first=o.report.beforeJ-change;last=o.report.afterJ;externalChangeJ+=change;
  work+=o.report.work;req(work<=20000000,'work cap');freeDriftJ+=o.report.freeDriftJ;impulseChangeJ+=o.report.impulseChangeJ;projectionChangeJ+=o.report.projectionChangeJ;
  constraints.push({substep:k,grips:o.report.grips,...(extension?{joints:o.report.joints,fixedContactReactions:o.report.fixedContactReactions,...(observeMobileReactions?{mobileContactReactions:o.report.mobileContactReactions}:{}),...(toolFrictionPairs.length?{toolFriction:o.report.toolFriction}:{})}:{})});s={...o.state,version:6,actuators:s.actuators};
 }
 s.timeS=state.timeS+durationS;validate(s);
 return copy({state:s,report:{beforeJ:first,afterJ:last,externalChangeJ,workUJ,exportedWorkJ,freeDriftJ,impulseChangeJ,projectionChangeJ,closureJ:last-first-externalChangeJ-freeDriftJ-impulseChangeJ-projectionChangeJ,work,receipts,constraints,...(compiled||profile||islands||kernel!=='reference'||jointWarm||residual?{execution}:{})}});
}
export function observeActuatedConstraints(s){const ids=validate(s);return copy(s.grips.map(g=>{const a=ids.get(g.a),b=ids.get(g.b),pa=world(a,g.anchorALocalM),pb=world(b,g.anchorBLocalM);return {...g,anchorAWorldM:pa,anchorBWorldM:pb,anchorGapM:norm(sub(pa,pb)),...(g.axisALocal?{axisAWorld:rot(a.orientation,g.axisALocal),axisBWorld:rot(b.orientation,g.axisBLocal),axisErrorRad:Math.acos(Math.max(-1,Math.min(1,dot(rot(a.orientation,g.axisALocal),rot(b.orientation,g.axisBLocal)))))}:{})};}));}
export const actuatedManipulationPort=Object.freeze({version:1,create:createActuatedWorld,attach:attachActuatedConstraint,release:releaseActuatedConstraint,step:stepActuatedWorld,observe:observeActuatedConstraints});
