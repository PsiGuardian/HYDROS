// Synthetic one-axis fixture. Not a real motor/frame calibration.
import {HydrosMaterials} from '../materials.js';
import {solveParallelThermalMounts,evaluateThermalClearance,evaluateAxialThermalFit} from '../thermomechanica.js';
import {exchangeLumpedHeat} from '../thermal-exchange.js';
import {certifyTranslationalForceWindow} from '../anticipatio.js';
const registry=new HydrosMaterials();
for(const id of ['A','B'])registry.registerSubstance({id,revision:1,properties:{},provenance:{kind:'fixture',source:'synthetic analytic fixture'}});
const profile=(id,alpha,softening=false)=>({materialRef:{id,revision:1},axis:0,revision:1,status:'estimated',source:'synthetic analytic fixture, not real material data',referenceTemperatureK:300,
 samples:[250,300,400,500].map(T=>({temperatureK:T,youngPa:1e9,expansionPerK:alpha,tensileLimitPa:1e7,compressiveLimitPa:softening&&T>=400?5e5:softening?2e6:1e7}))});
const member=(id,T,alpha=1e-5,softening=false)=>({id,profile:profile(id,alpha,softening),temperatureK:T,referenceLengthM:1,areaM2:.01});
const thermal=exchangeLumpedHeat({temperatureAK:400,temperatureBK:300,capacityAJperK:30,capacityBJperK:10,conductanceWperK:10,durationS:10});
const parallel=(T)=>solveParallelThermalMounts(registry,{loadN:5000,movingMassKg:10,mounts:[{id:'one',availableSpanM:1,members:[member('A',300)]},{id:'two',availableSpanM:1.001,members:[member('B',T)]}]});
const gap=T=>evaluateThermalClearance(registry,{span:{...member('A',300,0),referenceLengthM:1.001},insert:member('B',T,2e-5)});
const fit=T=>evaluateAxialThermalFit(registry,{availableSpanM:1,members:[member('A',T,1e-5,true)]});
const summarize=r=>({status:r.status,closureM:r.closureM,reactionN:r.reactions.map(x=>x.compressionForceN),naturalFrequencyHz:r.naturalFrequencyHz,forceResidualN:r.forceResidualN});
const summaryFit=r=>({status:r.status,freeClearanceM:r.freeClearanceM,compressionForceN:r.compressionForceN,stressPa:r.members[0].stressPa,remainingStressPa:r.members[0].remainingStressPa,storedElasticJ:r.storedElasticJ});
const deadline=certifyTranslationalForceWindow({massALowerKg:3,massBLowerKg:6,netForceAUpperN:1,netForceBUpperN:1,initialDeformationUpperM:0,relativeSpeedUpperMps:0,deformationCapacityLowerM:1,stepS:.25,maxSteps:100});
console.log(JSON.stringify({fixture:'synthetic',gapColdM:gap(300).clearanceM,gapHotM:gap(400).clearanceM,thermal,coldMounts:summarize(parallel(300)),heatedMounts:summarize(parallel(thermal.temperatureBK)),fitCold:summaryFit(fit(300)),fitHot:summaryFit(fit(400)),deadline},null,2));
