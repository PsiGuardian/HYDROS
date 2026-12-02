// LOCOMOTIO: bounded cyclic feedback on a native articulated world.
// No prescribed poses, external wrenches or modified contact coefficients.
import {cinematicaPort as cin} from './cinematica.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS LOCOMOTIO: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const integer=(x,l,h)=>Number.isInteger(x)&&x>=l&&x<=h;
const copy=x=>JSON.parse(JSON.stringify(x));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
function measures(s){const bs=s.bodies.filter(b=>!b.fixed),mass=bs.reduce((n,b)=>n+b.massKg,0);req(mass>0,'mobile mass');const weighted=k=>bs.reduce((v,b)=>add(v,mul(b[k],b.massKg)),[0,0,0]);return {massKg:mass,centreOfMassM:mul(weighted('positionM'),1/mass),momentumKgMps:weighted('velocityMps')};}
function validate(s){
 req(s?.version===1&&integer(s.tick,0,1e9)&&s.mechanics?.version===8,'snapshot');
 const m=s.mechanics,p=s.profile,obs=cin.observe(m),ids=new Map(m.bodies.map(b=>[b.id,b]));
 req(m.gravityMps2[0]===0&&m.gravityMps2[1]<0&&m.gravityMps2[2]===0,'vertical gravity');
 req(p&&integer(p.cycleSteps,4,2048)&&num(p.sampleS,1e-5,.05)&&integer(p.actuationSteps,1,16)&&p.sampleS/p.actuationSteps>=1e-6&&integer(p.iterations,1,64)&&num(p.skinM,1e-6,.001),'cycle settings');
 req(Array.isArray(p.feet)&&p.feet.length===2&&new Set(p.feet).size===2&&p.feet.every(id=>ids.has(id)&&!ids.get(id).fixed),'two feet');
 req(Array.isArray(p.tracks)&&p.tracks.length>=2&&p.tracks.length<=32&&new Set(p.tracks.map(t=>t.jointId)).size===p.tracks.length,'motor tracks');
 // Isolated mobile mechanism interacts with fixed environment only by contacts.
 req(obs.joints.every(j=>!ids.get(j.a).fixed&&!ids.get(j.b).fixed)&&obs.grips.every(g=>g.status!=='active'||!ids.get(g.a).fixed&&!ids.get(g.b).fixed),'fixed attachment unsupported');
 for(const t of p.tracks){const j=obs.joints.find(j=>j.id===t.jointId);req(j&&j.kind!=='ball'&&j.maxMotorEffort>0&&num(t.offset,j.min,j.max)&&num(t.amplitude,0,j.max-j.min)&&t.offset-t.amplitude>=j.min-1e-12&&t.offset+t.amplitude<=j.max+1e-12&&num(t.phaseTurns,0,1)&&num(t.kp,0,1e8)&&num(t.kd,0,1e8)&&num(t.activationCostW,0,1e6)&&num(t.coactivation??0,0,.5),'track');}
 return obs;
}
export function createLocomotio(mechanics,profile){const s=copy({version:1,tick:0,mechanics,profile});validate(s);return s;}
export function locomotioCommands(s){
 validate(s);const p=s.profile,phase=(s.tick%p.cycleSteps)/p.cycleSteps;
 return p.tracks.map(t=>{const target=t.offset+t.amplitude*Math.cos(2*Math.PI*(phase+t.phaseTurns));const f=cin.feedback(s.mechanics,{jointId:t.jointId,target,kp:t.kp,kd:t.kd,activationCostW:t.activationCostW,coactivation:t.coactivation??0});return {...f,target};});
}
// Shared native sample and telemetry for periodic and event-driven controllers.
export function advanceLocomotioSample(mechanics,p,commands,execution={}){
 req(execution&&typeof execution==='object'&&!Array.isArray(execution)&&Object.keys(execution).every(k=>['compiled','islands','exactSleep','profile','topology','kernel','jointWarm','residual','accelerator','continuum','continuumContext','equilibrium','geometryBatch'].includes(k)),'execution options');
 const out=cin.step(mechanics,{durationS:p.sampleS,actuationSteps:p.actuationSteps,iterations:p.iterations,skinM:p.skinM,contractions:commands.map(x=>x.command),...execution});
 return measureLocomotioSample(mechanics,p,commands,out);
}
// Scoped receipts from the same authoritative shared solve; no private solve.
export function measureLocomotioSample(mechanics,p,commands,out,externalImpulseNs=[0,0,0]){
 const before=measures(mechanics),after=measures(out.state),impulses=out.report.constraints.flatMap(x=>x.fixedContactReactions);
 const groundImpulse=impulses.reduce((v,x)=>add(v,x.impulseOnMobileNs),[0,0,0]);
 const feet=p.feet.map(id=>({id,impulseNs:impulses.filter(x=>x.mobileId===id).reduce((v,x)=>add(v,x.impulseOnMobileNs),[0,0,0])}));
 const y=feet.reduce((n,f)=>n+f.impulseNs[1],0);for(const f of feet){f.meanVerticalReactionN=f.impulseNs[1]/p.sampleS;f.verticalShare=y>0&&feet.every(x=>x.impulseNs[1]>=0)?f.impulseNs[1]/y:null;}
 const gravityImpulse=mul(mechanics.gravityMps2,before.massKg*p.sampleS),momentumResidual=sub(sub(after.momentumKgMps,before.momentumKgMps),add(add(groundImpulse,gravityImpulse),externalImpulseNs));
 const receipt={physicalDurationS:p.sampleS,before,after,displacementM:sub(after.centreOfMassM,before.centreOfMassM),groundImpulseNs:groundImpulse,gravityImpulseNs:gravityImpulse,...(externalImpulseNs.some(x=>x!==0)?{externalMobileImpulseNs:externalImpulseNs}:{}),momentumResidualKgMps:momentumResidual,feet,workUJ:out.report.workUJ,activationUJ:out.report.receipts.reduce((n,x)=>n+(x.activationCostUJ??0),0),mechanicalWorkUJ:out.report.receipts.reduce((n,x)=>n+(x.mechanicalWorkUJ??0),0),measurements:commands.map(x=>({jointId:x.command.jointId,target:x.target,...x.measurement})),solver:out.report};
 return {mechanics:out.state,receipt};
}
export function stepLocomotio(s){
 const commands=locomotioCommands(s),p=s.profile;req(s.tick<1e9,'tick cap');
 const out=advanceLocomotioSample(s.mechanics,p,commands);
 return copy({state:{...s,tick:s.tick+1,mechanics:out.mechanics},receipt:{tick:s.tick,cycleIndex:Math.floor(s.tick/p.cycleSteps),phaseTurns:(s.tick%p.cycleSteps)/p.cycleSteps,...out.receipt}});
}
export function observeLocomotio(s){const obs=validate(s);return copy({tick:s.tick,phaseTurns:(s.tick%s.profile.cycleSteps)/s.profile.cycleSteps,physicalTimeS:s.mechanics.timeS,...measures(s.mechanics),feet:s.profile.feet,joints:obs.joints,actuators:obs.actuators});}
export const locomotioPort=Object.freeze({version:1,create:createLocomotio,commands:locomotioCommands,step:stepLocomotio,observe:observeLocomotio});
