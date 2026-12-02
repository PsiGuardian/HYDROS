import {performance} from 'node:perf_hooks';
import {cinematicaPort as cin,stabilitasPort as st} from '../index.js';
import {convexWorldManifold} from '../rigid-contact.js';
import {createArticulatioFixture} from './articulatio-fixture.js';
const mode=process.argv[2]??'short',goal=mode==='short'?16:Number(mode);
if(![16,256,1024,4096,16384].includes(goal))throw Error('campaign');
function run(name,config,eq){
 let s=createArticulatioFixture(config),samples=0,workUJ=0,peakAxis={},peakGap={},internal={},closure=0,momentum=0,maxLateral=0,minCapture=null,error=null,correctionUJ=0,iterationSum=0,peakAngularMomentum=0,pressureSamples=0;
 const start=performance.now(),origin=st.observe(s).direction.centreOfMassM,opts={compiled:true,topology:cin.compileTopology(s.event.mechanics),...(eq?{equilibrium:eq}:{})};
 const connected=new Set(s.event.mechanics.joints.map(j=>[j.a,j.b].sort().join(':')));
 try{while(s.event.completedSteps<goal&&s.mode!=='stalled'&&samples<Math.min(goal*160+600,500000)&&performance.now()-start<1800000){
 const o=st.step(s,opts),r=o.receipt;s=o.state;samples++;workUJ+=r.workUJ;if(r.directio){peakAngularMomentum=Math.max(peakAngularMomentum,Math.hypot(...r.directio.angularMomentumKgM2ps));if(r.directio.pressure.pointXZ)pressureSamples++;}iterationSum+=r.cohaerentia?.iterations??s.event.profile.iterations;for(const q of r.solver.receipts)if(q.kind==='equilibrium')correctionUJ+=q.workUJ;
 for(const c of r.solver.constraints)for(const j of c.joints){peakAxis[j.id]=Math.max(peakAxis[j.id]??0,j.peakAxisErrorRad);peakGap[j.id]=Math.max(peakGap[j.id]??0,j.peakGapM);}
 closure=Math.max(closure,Math.abs(r.solver.closureJ));momentum=Math.max(momentum,Math.hypot(...r.momentumResidualKgMps));maxLateral=Math.max(maxLateral,Math.abs(r.direction.lateralOffsetM));
 const margin=r.homoeostasis.support?.captureMarginM;if(Number.isFinite(margin))minCapture=minCapture===null?margin:Math.min(minCapture,margin);
 const bs=s.event.mechanics.bodies.filter(b=>!b.fixed);
 for(let i=0;i<bs.length;i++)for(let j=i+1;j<bs.length;j++){const key=[bs[i].id,bs[j].id].sort().join(':');if(connected.has(key))continue;for(const p of convexWorldManifold(bs[i],bs[j]))if(p.depthM>0)internal[key]=Math.max(internal[key]??0,p.depthM);}
 }}catch(e){error=String(e);}
 if(workUJ!==s.event.mechanics.actuators[0].spentUJ||closure>1e-7||momentum>1e-7)throw Error('ledger audit');
 const forward=st.observe(s).direction.centreOfMassM[0]-origin[0],physicalS=s.event.mechanics.timeS;
 console.log(JSON.stringify({name,goal,steps:s.event.completedSteps,samples,physicalS,elapsedMs:performance.now()-start,workUJ,correctionUJ,peakAngularMomentum,pressureSamples,meanIterations:samples?iterationSum/samples:null,forward,joulesPerMetre:forward>0?workUJ/1e6/forward:null,speedMps:physicalS>0?forward/physicalS:null,peakAxis,peakGap,internal,maxLateral,minCapture,closure,momentum,recoveries:s.recoveryTotal,reason:error??s.reason??(s.event.completedSteps<goal?'campaign cap':null),completed:s.event.completedSteps===goal}));
}
const active={aequilibrium:{stanceYawScale:.25}},eq={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
const directio={swingGain:.5,stanceGain:.2,rollGain:.02,yawMomentumGain:.1,decoupleStride:true};
const cohaerentia={minIterations:32,maxIterations:64,warningFraction:.1,pathGain:.5,recoveryFraction:.75,anticipationS:.12};
const concordia={pressureGain:.2,maxPressureOffsetM:.008,effortFraction:.95,coactivationScale:0,momentumWeight:.5};
const candidate={...active,directio,cohaerentia,concordia};
if(mode==='short'){run('cohaerentia-reference',{...active,cohaerentia},eq);run('directio-reference',{...active,directio},eq);run('concordia',candidate,eq);run('no-pressure',{...candidate,concordia:{...concordia,pressureGain:0}},eq);run('full-effort',{...candidate,concordia:{...concordia,effortFraction:1}},eq);run('perturbed',{...candidate,perturbationMps:.04},eq);}
else run('concordia',candidate,eq);
