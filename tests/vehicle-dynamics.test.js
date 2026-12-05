import test from 'node:test';
import assert from 'node:assert/strict';
import {stepCoupledVehicle as step} from '../vehicle-dynamics.js';
import {initializeSuspensionInertia} from '../suspension.js';
import {loadCapability} from '../plugin.js';
const ids=['FL','FR','RL','RR'];
const wheels=ids.map((id,i)=>({id,longM:i<2?1.3:-1.3,crossM:i%2===0?.8:-.8,radiusM:.324,inertiaKgM2:1.2,driven:i>=2,braked:true,normalN:3678.75,friction:.8,slipStiffnessNsPerM:1800,lateralStiffnessNsPerM:3500,steerRad:0}));
const planar={wheels,groups:[{wheels:ids.slice(2),primary:true,weight:1,kind:'open',biasRatio:1}],mode:'primary',state:{mode:'primary',speedMps:0,lateralMps:0,yawRateRadS:0,angularRadS:[0,0,0,0],budget:{initialWorkUJ:1e12,workUJ:1e12,spentUJ:0}},driveTorqueNm:600,brakeTorqueNm:[0,0,0,0],durationS:.004,massKg:1500,yawInertiaKgM2:2400,maxMotorPowerW:80000,parkingCaptureSpeedMps:.01};
const vertical={config:{downwardForceN:14715,supports:wheels.map(w=>({id:w.id,longM:w.longM,crossM:w.crossM,groundHeightM:0,freeLengthM:.65,suspensionStiffnessNpm:30000,tireStiffnessNpm:180000,maxSuspensionCompressionM:.25,maxTireCompressionM:.08,contactAreaM2:.025,allowablePressurePa:1e6}))},sprungMassKg:1340,wheelMassKg:[40,40,40,40],tireRadiusM:wheels.map(w=>w.radiusM),pitchInertiaKgM2:2200,rollInertiaKgM2:800,dampingNspm:[1200,1200,1200,1200],maxExtensionM:[.3,.3,.3,.3],durationS:.004,groundHeightsM:[0,0,0,0]};
const init=initializeSuspensionInertia(vertical);assert.ok(init.accepted,init.reason);
const base={planar,vertical:{...vertical,state:init.state},contactLeverM:.5};
function advance(x){const r=step(x);assert.ok(r.accepted,r.reason);assert.ok(r.iterations<=12);assert.ok(Math.abs(r.residualJ)<1e-6);assert.ok(Math.abs(r.exchangeResidualJ)<1e-7);assert.ok(r.dampingLossJ>=0);for(let i=0;i<4;i++){const w=r.wheels[i];assert.ok(Math.hypot(w.forceN,w.lateralForceN)<=r.supports[i].midForceN*x.planar.wheels[i].friction+1e-8);}return {r,x:{...x,planar:{...x.planar,state:r.state},vertical:{...x.vertical,state:r.verticalState}}};}
function run(x,count){let r,energy=0,source=0,maxIterations=0;for(let i=0;i<count;i++){({x,r}=advance(x));energy+=r.motorWorkJ-r.brakeLossJ-r.slipLossJ-r.differentialLossJ-r.deltaSpinJ-r.deltaTranslationJ-r.deltaYawJ-r.deltaVerticalKineticJ-r.deltaVerticalElasticJ-r.deltaVerticalPotentialJ-r.dampingLossJ;source+=r.sourceWorkUJ;maxIterations=Math.max(maxIterations,r.iterations);}assert.ok(Math.abs(energy)<1e-5,energy);assert.equal(x.planar.state.budget.spentUJ,source);return {x,r,maxIterations};}
test('acceleration lifts front, transfers load rearward, reciprocal work and single source debit',async()=>{const {r,x}=run(base,500);assert.ok(r.verticalState.longSlope>0);assert.ok(r.supports[0].forceAfterN+r.supports[1].forceAfterN<14715/2);assert.ok(r.supports[2].forceAfterN+r.supports[3].forceAfterN>14715/2);assert.ok(x.planar.state.speedMps>1);assert.equal(await loadCapability('vehicle-dynamics.stepCoupledVehicle'),step);});
test('mirrored steering produces mirrored roll, yaw and equal source work',()=>{const turn=a=>({...base,planar:{...planar,wheels:wheels.map((w,i)=>({...w,steerRad:i<2?a:0}))}});const a=run(turn(.32),500),b=run(turn(-.32),500);assert.ok(a.r.verticalState.crossSlope*b.r.verticalState.crossSlope<0);assert.ok(Math.abs(a.r.verticalState.crossSlope+b.r.verticalState.crossSlope)<1e-9);assert.ok(Math.abs(a.r.state.yawRateRadS+b.r.state.yawRateRadS)<1e-9);assert.ok(Math.abs(a.r.state.budget.spentUJ-b.r.state.budget.spentUJ)<=1);});
test('stationary no source work and zero lever independent comparison',()=>{const r=advance({...base,planar:{...planar,driveTorqueNm:0}}).r;assert.equal(r.sourceWorkUJ,0);assert.ok(Math.abs(r.verticalState.verticalMps)<1e-10);const q=run({...base,contactLeverM:0},20).r;assert.equal(q.contactExchangeJ,0);assert.ok(Math.abs(q.verticalState.longSlope)<1e-10);});
test('invalid identity and nonhorizontal support reject; refusal leaves both states unchanged',()=>{assert.throws(()=>step({...base,planar:{...planar,massKg:1600}}),/mass identity/);assert.throws(()=>step({...base,vertical:{...base.vertical,groundHeightsM:[.01,0,0,0]}}),/horizontal/);const x={...base,planar:{...planar,state:{...planar.state,budget:{initialWorkUJ:0,workUJ:0,spentUJ:0}}}};const before=JSON.stringify(x);assert.equal(step(x).reason,'planar:insufficient-work');assert.equal(JSON.stringify(x),before);});

test('terrain coupling climbs and descends with reciprocal support work',async()=>{
 const step=await loadCapability('vehicle-dynamics.stepTerrainVehicle');
 for(const coupled of [false,true])for(const grade of [-.08,.08]){
  let z=0,p=structuredClone(planar),v=structuredClone(vertical),energy=0,work=0,source=0;
  const sample=(dx,dz,yaw)=>wheels.map(w=>grade*(z+dz+Math.cos(yaw)*w.longM-Math.sin(yaw)*w.crossM));
  v.config.supports=v.config.supports.map((w,i)=>({...w,groundHeightM:sample(0,0,0)[i]}));
  v.state=initializeSuspensionInertia(v).state;
  for(let i=0;i<250;i++){
   const r=step({planar:p,vertical:coupled?v:undefined,contactLeverM:.5,sampleHeights:sample});assert.ok(r.accepted,r.reason);
   energy+=r.motorWorkJ+r.externalWorkJ-r.brakeLossJ-r.slipLossJ-r.differentialLossJ-r.deltaSpinJ-r.deltaTranslationJ-r.deltaYawJ-(r.deltaVerticalKineticJ??0)-(r.deltaVerticalElasticJ??0)-(r.deltaVerticalPotentialJ??0)-(r.dampingLossJ??0);
   work+=r.terrainWorkJ;source+=r.sourceWorkUJ;z+=r.dzM;p={...p,state:r.state};if(coupled)v={...v,state:r.verticalState};
  }
  assert.ok(z>0);assert.ok(work*grade>0);assert.ok(Math.abs(energy)<1e-4,energy);assert.equal(p.state.budget.spentUJ,source);
 }
});

test('terrain parking brake holds on slope; unbraked car rolls downhill; excessive slope refuses atomically',async()=>{
 const step=await loadCapability('vehicle-dynamics.stepTerrainVehicle'),p={...planar,driveTorqueNm:0};
 const sample=(dx,dz,yaw)=>wheels.map(w=>.08*(dz+Math.cos(yaw)*w.longM-Math.sin(yaw)*w.crossM));
 const parked=step({planar:{...p,brakeTorqueNm:[600,600,600,600]},sampleHeights:sample});assert.ok(parked.accepted,parked.reason);assert.equal(parked.state.speedMps,0);assert.equal(parked.sourceWorkUJ,0);
 const free=step({planar:p,sampleHeights:sample});assert.ok(free.accepted,free.reason);assert.ok(free.state.speedMps<0);assert.ok(free.externalWorkJ>0);assert.equal(free.sourceWorkUJ,0);
 const before=JSON.stringify(p),bad=step({planar:p,sampleHeights:(dx,dz,yaw)=>sample(dx,dz,yaw).map(h=>h*4)});assert.equal(bad.reason,'terrain-grade');assert.equal(JSON.stringify(p),before);
});

test('bounded parkable coupled tail preserves work and refuses to erase active oscillation',async()=>{
 const stepParkable=await loadCapability('vehicle-dynamics.stepParkableVehicle');
 const restCapture={maxEnergyJ:.001,maxPointDisplacementM:.0001,maxPointSpeedMps:.001};
 let {x}=run({...base,planar:{...planar,wheels:wheels.map((w,i)=>({...w,steerRad:i<2?.25:0}))}},500);
 x={...x,planar:{...x.planar,driveTorqueNm:0,brakeTorqueNm:[600,600,600,600]}};
 let captured=null,loss=0,balance=0,steps=0;const spent=x.planar.state.budget.spentUJ;
 for(;steps<4000;steps++){
  const before=JSON.stringify(x),r=stepParkable({...x,restCapture});assert.ok(r.accepted,r.reason);assert.equal(JSON.stringify(x),before);
  balance+=r.motorWorkJ-r.brakeLossJ-r.slipLossJ-r.differentialLossJ-r.deltaSpinJ-r.deltaTranslationJ-r.deltaYawJ-r.deltaVerticalKineticJ-r.deltaVerticalElasticJ-r.deltaVerticalPotentialJ-r.dampingLossJ-(r.settlingLossJ??0);
  loss+=r.settlingLossJ??0;x={...x,planar:{...x.planar,state:r.state},vertical:{...x.vertical,state:r.verticalState}};
  if(r.restCapture){captured=r;break;}
 }
 assert.ok(captured,`not captured in ${steps} steps: ${JSON.stringify(x.planar.state)} / ${JSON.stringify(x.vertical.state)}`);assert.deepEqual(x.vertical.state,init.state);assert.equal(x.planar.state.speedMps,0);assert.equal(x.planar.state.yawRateRadS,0);assert.equal(x.planar.state.lateralMps,0);assert.ok(loss>0&&loss<=restCapture.maxEnergyJ);assert.ok(Math.abs(balance)<1e-5,balance);assert.equal(x.planar.state.budget.spentUJ,spent);
 const wake=stepParkable({...x,restCapture,planar:{...x.planar,driveTorqueNm:600,brakeTorqueNm:[0,0,0,0]}});assert.ok(wake.accepted&&wake.state.speedMps>0&&wake.sourceWorkUJ>0);assert.equal(wake.restCapture,undefined);
});

test('prepared INERTIA interval reuses only immutable coefficients, preserves receipts and isolates callers',async()=>{
 const compile=await loadCapability('suspension.compileSuspensionInertiaInterval'),step=await loadCapability('suspension.stepSuspensionInertia');
 const input=structuredClone(base.vertical);input.state.wheels[0].verticalMps=.2;input.groundHeightsM[1]=.003;
 const prepared=compile(input),expected=[];
 for(const a of [-1200,0,500,1200]){const moments={requiredLongMomentNm:a,requiredCrossMomentNm:-a*.3};const r=step({...input,config:{...input.config,...moments}});assert.ok(r.accepted,r.reason);assert.deepEqual(prepared.solve(moments),r);expected.push([moments,r]);}
 input.config.supports[0].suspensionStiffnessNpm*=2;input.maxExtensionM[0]=0;input.state.wheels[0].heightM+=1;input.groundHeightsM[1]=.1;
 for(const [moments,r] of expected.reverse())assert.deepEqual(prepared.solve(moments),r);
 assert.throws(()=>prepared.solve({requiredLongMomentNm:NaN}),RangeError);
});
test('settling bounds refuse energetic, unsupported and undamped states; no drive or released brake capture',async()=>{
 const settle=await loadCapability('suspension.settleSuspensionInertia'),park=await loadCapability('vehicle-dynamics.stepParkableVehicle');
 const limits={maxEnergyJ:.001,maxPointDisplacementM:.0001,maxPointSpeedMps:.001};
 const v=structuredClone(base.vertical);v.state.wheels[0].verticalMps=.1;assert.equal(settle(v,limits).accepted,false);v.state.wheels[0].verticalMps=0;v.state.wheels[0].heightM+=.1;assert.equal(settle(v,limits).accepted,false);
 assert.equal(settle({...base.vertical,dampingNspm:[0,1200,1200,1200]},limits).accepted,false);assert.equal(settle({...base.vertical,groundHeightsM:[.001,0,0,0]},limits).accepted,false);
 const tiny=structuredClone(base.vertical);tiny.state.wheels[0].verticalMps=.0002;const r=settle(tiny,limits);assert.ok(r.accepted,r.reason);assert.ok(r.settlingLossJ>0);assert.ok(r.maxTailDisplacementM<=limits.maxPointDisplacementM&&r.maxTailSpeedMps<=limits.maxPointSpeedMps);assert.deepEqual(r.state,init.state);
 const unbraked={...base,vertical:tiny,planar:{...planar,driveTorqueNm:0,parkingCaptureSpeedMps:0}};assert.deepEqual(park({...unbraked,restCapture:limits}),step(unbraked));
});
