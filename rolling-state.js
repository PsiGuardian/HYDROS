// Reduced, standalone rolling domain. The host must not attach this budget to
// an independently simulated body or use its dissipated work a second time.
import {evaluateWheelLoads,evaluateRollingForce} from './kinematics.js';
import {validWorkBudget,debitWorkBudget} from './work-budget.js';
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS ROLLING: '+m);};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const copy=x=>JSON.parse(JSON.stringify(x));
const MAX_REVISION=100000;
const keys=['massKg','gravityMps2','gradeLong','gradeCross','halfWheelbaseM','halfTrackM','cgHeightM','cgLongM','cgCrossM'];
const wheelKeys=['areaM2','allowablePressurePa','friction','radiusM','inertiaKgM2','rollingCoefficient','driven','braked'];
const limitKeys=['maxDriveN','maxBrakeN','maxDriveW','maxBrakeW'];
const ledgerKeys=['gravityWorkJ','driveWorkJ','rollingLossJ','brakeLossJ','roundingUJ'];
function configuration(input){
 check(input&&Array.isArray(input.wheels)&&input.wheels.length===4,'config');
 const c=Object.fromEntries(keys.map(k=>[k,k==='gravityMps2'?input[k]??9.81:input[k]]));
 c.wheels=Array.from(input.wheels,w=>{check(w,'wheel');return Object.fromEntries(wheelKeys.map(k=>[k,w[k]]));});
 for(const k of limitKeys){check(num(input[k],0,1e9),'actuator limit');c[k]=input[k];}
 check(evaluateWheelLoads(c).accepted,'initial planar support');return c;
}
function kinetic(c,v){return .5*(c.massKg+c.wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM**2,0))*v*v;}
function audit(s){
 check(s?.version===1&&Number.isSafeInteger(s.revision)&&num(s.revision,0,MAX_REVISION),'revision');
 check(JSON.stringify(configuration(s.config))===JSON.stringify(s.config),'canonical configuration');
 check(num(s.initialSpeedMps,-300,300)&&num(s.speedMps,-300,300)&&num(s.positionM,-1e9,1e9)&&num(s.timeS,0,1e8)&&validWorkBudget(s.budget),'state');
 check(s.ledger&&ledgerKeys.every(k=>num(s.ledger[k],k==='gravityWorkJ'?-1e18:0,1e18)),'energy ledger');
 const l=s.ledger,delta=kinetic(s.config,s.speedMps)-kinetic(s.config,s.initialSpeedMps);
 const residualJ=l.gravityWorkJ+l.driveWorkJ-l.rollingLossJ-l.brakeLossJ-delta;
 const workResidualUJ=s.budget.spentUJ-l.driveWorkJ*1e6-l.roundingUJ;
 const tolerance=128*Number.EPSILON*(s.revision+1);
 check(Math.abs(residualJ)<=tolerance*Math.max(1,Math.abs(l.gravityWorkJ),l.driveWorkJ,l.rollingLossJ,l.brakeLossJ,Math.abs(delta)),'mechanical energy balance');
 check(Math.abs(workResidualUJ)<=tolerance*Math.max(1,s.budget.spentUJ)&&l.roundingUJ<=s.revision,'reservoir balance');
 if(s.revision===0)check(s.last===null&&s.timeS===0&&s.positionM===0&&s.speedMps===s.initialSpeedMps&&s.budget.spentUJ===0&&ledgerKeys.every(k=>l[k]===0),'genesis');
 else check(s.last?.command?.expectedRevision===s.revision-1&&s.last?.receipt?.revision===s.revision&&s.last.receipt.speedMps===s.speedMps&&s.last.receipt.positionM===s.positionM&&s.last.receipt.timeS===s.timeS&&s.last.receipt.workRemainingUJ===s.budget.workUJ,'last receipt');
 return {revision:s.revision,workRemainingUJ:s.budget.workUJ,workSpentUJ:s.budget.spentUJ,kineticJ:kinetic(s.config,s.speedMps),deltaKineticJ:delta,residualJ,workResidualUJ};
}
export function createRollingState({config,initialSpeedMps=0,workUJ}={}){
 const s={version:1,revision:0,config:configuration(config),initialSpeedMps,speedMps:initialSpeedMps,positionM:0,timeS:0,budget:{initialWorkUJ:workUJ,workUJ,spentUJ:0},ledger:Object.fromEntries(ledgerKeys.map(k=>[k,0])),last:null};audit(s);return s;
}
export function auditRollingState(s){return audit(s);}
export function stepRollingState(state,command){
 audit(state);check(command&&Number.isSafeInteger(command.expectedRevision)&&num(command.expectedRevision,0,MAX_REVISION)&&num(command.durationS,1e-4,100)&&num(command.requestedEffortN,-1e8,1e8)&&(command.direction===1||command.direction===-1),'command');
 const c={expectedRevision:command.expectedRevision,durationS:command.durationS,requestedEffortN:command.requestedEffortN,direction:command.direction};
 const refuse=(reason,diagnostic=null)=>({accepted:false,reason,state:copy(state),receipt:null,diagnostic});
 if(state.last&&c.expectedRevision===state.revision-1){check(JSON.stringify(c)===JSON.stringify(state.last.command),'transaction conflict');return {accepted:true,retry:true,state:copy(state),receipt:copy(state.last.receipt)};}
 check(c.expectedRevision===state.revision&&state.revision<MAX_REVISION,'revision conflict');
 if(state.speedMps!==0&&Math.sign(state.speedMps)!==c.direction)return refuse('direction-change');
 const p=state.config;
 if(c.requestedEffortN>p.maxDriveN||-c.requestedEffortN>p.maxBrakeN)return refuse('actuator-force');
 const motion=evaluateRollingForce({...p,...c,initialSpeedMps:Math.abs(state.speedMps)});
 if(!motion.accepted)return refuse(motion.reason,motion);
 if(motion.peakDrivePowerW>p.maxDriveW||motion.peakBrakePowerW>p.maxBrakeW)return refuse('actuator-power',motion);
 const workUJ=Math.ceil(motion.driveWorkJ*1e6),s=copy(state);
 if(!debitWorkBudget(s.budget,workUJ))return refuse('work-budget',motion);
 s.speedMps=motion.speedMps===0?0:c.direction*motion.speedMps;s.positionM+=c.direction*motion.distanceM;s.timeS+=motion.durationS;s.revision++;
 for(const k of ledgerKeys.slice(0,4))s.ledger[k]+=motion[k];s.ledger.roundingUJ+=workUJ-motion.driveWorkJ*1e6;
 const receipt={revision:s.revision,speedMps:s.speedMps,positionM:s.positionM,timeS:s.timeS,workUJ,workRemainingUJ:s.budget.workUJ,motion};s.last={command:copy(c),receipt:copy(receipt)};audit(s);
 return {accepted:true,retry:false,state:s,receipt:copy(receipt)};
}
