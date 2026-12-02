// PERPETUITAS — explicitly isolated, synchronized locomotion worlds.
// No cross-world collisions or transfer of momentum/matter; not a shared world.
import {stabilitasPort as st} from './locomotio-event.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS PERPETUITAS ENSEMBLE: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
function validate(s){
 req(s?.version===1&&s.model==='isolated-worlds'&&Array.isArray(s.members)&&s.members.length>=1&&s.members.length<=8&&Number.isInteger(s.tick)&&s.tick>=0&&s.tick<1e9,'state');
 req(new Set(s.members.map(x=>x.id)).size===s.members.length,'member identities');
 for(const m of s.members){req(typeof m.id==='string'&&m.id.length>0&&m.id.length<=96,'member id');const o=st.observe(m.state);req(o.tick===s.tick&&o.physicalTimeS===s.timeS&&m.state.event.profile.sampleS===s.sampleS,'clock alignment');}
}
export function createPerpetuitasEnsemble(members){
 req(Array.isArray(members)&&members.length>0,'members');
 const first=members[0].state,s={version:1,model:'isolated-worlds',tick:first.event.tick,timeS:first.event.mechanics.timeS,sampleS:first.event.profile.sampleS,members:copy(members)};validate(s);return s;
}
export function stepPerpetuitasEnsemble(s,executions=[]){
 validate(s);req(Array.isArray(executions)&&(executions.length===0||executions.length===s.members.length),'execution options');
 // Each step is pure. Any thrown refusal prevents the aggregate from being returned.
 const results=s.members.map((m,i)=>st.step(m.state,executions[i]??{}));
 const next={...s,tick:s.tick+1,timeS:results[0].state.event.mechanics.timeS,members:s.members.map((m,i)=>({id:m.id,state:results[i].state}))};
 validate(next);
 const workUJ=results.reduce((a,x)=>a+x.receipt.workUJ,0);req(Number.isSafeInteger(workUJ),'ensemble debit');
 return {state:next,report:{workUJ,members:results.map((x,i)=>({id:s.members[i].id,receipt:x.receipt,mode:x.state.mode,completedSteps:x.state.event.completedSteps}))}};
}
export const perpetuitasEnsemblePort=Object.freeze({version:1,create:createPerpetuitasEnsemble,step:stepPerpetuitasEnsemble});
