// Opt-in dynamic contact grip world. No pose prescription or separate collision solver.
import {createConvexHybridWorld} from './hybrid-world.js';
import {stepPersistentRigidWorld,convexWorldManifold,mixedRigidEnvelope} from './rigid-contact.js';
import {linearTimeOfImpact} from './linear-ccd.js';
import {rigidImpulse} from './manipulation.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS GRIP: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const v=x=>Array.isArray(x)&&x.length===3&&Array.from(x).every(n=>num(n,-1e6,1e6));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=x=>Math.hypot(...x),copy=x=>JSON.parse(JSON.stringify(x));
const id=x=>typeof x==='string'&&x.length>0&&x.length<=128;
function rot(q,v){const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));}
const local=(b,p)=>rot([b.orientation[0],...mul(b.orientation.slice(1),-1)],sub(p,b.positionM));
const world=(b,p)=>add(b.positionM,rot(b.orientation,p));
function validate(s){
 req(s?.version===5&&Array.isArray(s.grips)&&s.grips.length<=32&&Array.isArray(s.bodies)&&s.bodies.length<=128&&num(s.timeS,0,1e9),'state');
 createConvexHybridWorld(s);const ids=new Map(s.bodies.map(b=>[b.id,b]));req(new Set(s.grips.map(g=>g.id)).size===s.grips.length,'duplicate grip');
 const pairs=new Set();for(const g of s.grips){
  req(id(g.id)&&ids.has(g.a)&&ids.has(g.b)&&g.a!==g.b&&!(ids.get(g.a).fixed&&ids.get(g.b).fixed)&&['active','lost','released'].includes(g.status)&&v(g.anchorALocalM)&&v(g.anchorBLocalM)&&num(g.preloadN,0,1e8)&&num(g.friction,0,2)&&num(g.maxForceN,0,1e8)&&num(g.maxTorqueNm,0,1e10)&&num(g.releaseDistanceM,1e-5,.1),'grip schema');
  for(const [b,p] of [[ids.get(g.a),g.anchorALocalM],[ids.get(g.b),g.anchorBLocalM]])req(norm(p)<=norm(mixedRigidEnvelope(b))+.001,'anchor extent');
  if(g.status==='active'){const key=JSON.stringify([g.a,g.b].sort());req(!pairs.has(key),'duplicate active pair');pairs.add(key);}
 }return ids;
}
export function createGripWorld(config){return {...createConvexHybridWorld(config),version:5,grips:[]};}
export function attachGrip(state,command){
 const ids=validate(state),a=ids.get(command?.a),b=ids.get(command?.b);
 req(a&&b&&a!==b&&!(a.fixed&&b.fixed)&&id(command.id)&&!state.grips.some(g=>g.id===command.id)&&state.grips.length<32,'grip identity');
 req(!state.grips.some(g=>g.status==='active'&&((g.a===a.id&&g.b===b.id)||(g.b===a.id&&g.a===b.id))),'duplicate active pair');
 const points=convexWorldManifold(a,b);req(Number.isInteger(command.contactIndex)&&command.contactIndex>=0&&command.contactIndex<points.length,'confirmed contact required');const c=points[command.contactIndex];req(c.depthM<=.0001,'initial penetration');
 const g={id:command.id,a:a.id,b:b.id,anchorALocalM:local(a,c.pointM),anchorBLocalM:local(b,c.pointM),preloadN:command.preloadN,friction:command.friction,maxForceN:command.maxForceN,maxTorqueNm:command.maxTorqueNm,releaseDistanceM:command.releaseDistanceM,status:'active',reason:null};
 const s=copy(state);s.grips.push(g);validate(s);return copy(s);
}
export function releaseGrip(state,id){validate(state);const s=copy(state),g=s.grips.find(g=>g.id===id);req(g?.status==='active','active grip required');g.status='released';g.reason='command';return s;}
export function stepGripWorld(state,options={}){
 validate(state);const {skinM=1e-4,maxSteps=4096,...solver}=options;
 req(num(skinM,1e-6,.001)&&Number.isInteger(maxSteps)&&maxSteps>=1&&maxSteps<=4096,'step options');
 const out=stepPersistentRigidWorld({...state,version:2},solver,{skinM,maxSteps,query:linearTimeOfImpact,convex:true,grips:state.grips,broadphase:true});
 return {state:copy({...out.state,version:5}),report:copy(out.report)};
}
export function actuateGripBody(state,command){
 const ids=validate(state),b=ids.get(command?.body);req(b&&!b.fixed,'mobile actuator body');req(v(command.impulseNs),'impulse'); 
 // Explicit external impulse at the actuator centre, not an instantaneous relocation.
 const out=rigidImpulse(b,{impulseNs:command.impulseNs,pointM:b.positionM,durationS:command.effortIntervalS,maxForceN:command.maxForceN,maxTorqueNm:0,workBudgetJ:command.workBudgetJ});req(out.accepted,out.reason);
 const s=copy(state);s.bodies[s.bodies.findIndex(x=>x.id===b.id)]=out.body;s.cache=[];s.lastStepS=0;
 return {state:copy(s),receipt:{body:b.id,impulseNs:command.impulseNs.slice(),workJ:out.workJ,exportedWorkJ:out.exportedWorkJ,kineticChangeJ:out.kineticChangeJ,physicalTimeS:s.timeS,model:'external-centre-impulse'}};
}
export function observeGrips(state){const ids=validate(state);return copy(state.grips.map(g=>({...g,anchorAWorldM:world(ids.get(g.a),g.anchorALocalM),anchorBWorldM:world(ids.get(g.b),g.anchorBLocalM),anchorGapM:norm(sub(world(ids.get(g.a),g.anchorALocalM),world(ids.get(g.b),g.anchorBLocalM)))})));}
export const dynamicManipulationPort=Object.freeze({version:1,create:createGripWorld,attach:attachGrip,release:releaseGrip,step:stepGripWorld,actuate:actuateGripBody,observe:observeGrips});
