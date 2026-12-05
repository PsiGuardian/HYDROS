// Selective vendor ABI v1. Metadata only until a capability is requested.
// This entry point never starts a world, worker, scheduler or render loop.
const deepFreeze=value=>{if(value&&typeof value==='object'){for(const v of Object.values(value))deepFreeze(v);Object.freeze(value);}return value;};
export const manifest=deepFreeze({
  "abi": 1,
  "framework": "HYDROS",
  "frameworkVersion": "1.5.0",
  "sourceBase": "2da2b01c6886c0afcca512b82008906057a3f228",
  "modules": [
    "actuated-manipulation.js",
    "aeternitas.js",
    "analytic-protocol.js",
    "articulated-world.js",
    "autonomia.js",
    "cinematica.js",
    "circulation.js",
    "coexistentia.js",
    "cohaerentia.js",
    "compiler-protocol.js",
    "compositio.js",
    "contact-world.js",
    "contact.js",
    "continuous-world.js",
    "convex-contact.js",
    "dynamic-manipulation.js",
    "earthwork.js",
    "efficientia.js",
    "exsecutio.js",
    "fabricatio.js",
    "fluids-protocol.js",
    "fluids.js",
    "hybrid-world.js",
    "identitas.js",
    "integration-client.js",
    "integration.js",
    "kinematics.js",
    "kinesis.js",
    "landmarks.js",
    "ledger.js",
    "linear-ccd.js",
    "locomotio-event.js",
    "locomotio.js",
    "manipulation.js",
    "materials-protocol.js",
    "materials.js",
    "matter.js",
    "mechanics-protocol.js",
    "mechanics.js",
    "metabolism.js",
    "metabolismos.js",
    "multiphysics-analytic.js",
    "multiphysics-protocol.js",
    "multiphysics.js",
    "multiscale-protocol.js",
    "multitudo.js",
    "natura-reserves.js",
    "natura-tissue.js",
    "natura-wildlife.js",
    "natura.js",
    "nucleus-kernel.js",
    "numeric-kernel.js",
    "organogenesis.js",
    "parallelis.js",
    "perfusio.js",
    "perpetuitas-ensemble.js",
    "perturbatio.js",
    "physical-observation.js",
    "physical-world.js",
    "physiological-adaptation.js",
    "praevisio.js",
    "praxis-experiment.js",
    "radial-front.js",
    "reconstruction-stability.js",
    "regeneratio.js",
    "release.js",
    "rhythmos.js",
    "rigid-contact.js",
    "scala.js",
    "societas.js",
    "spatial-matter.js",
    "structure-analytic.js",
    "structure-compiler.js",
    "structure-ensemble.js",
    "structure-materials.js",
    "structure-multiscale.js",
    "structure-protocol.js",
    "structure.js",
    "terrain-support.js",
    "thermophase.js",
    "thermos-coupling.js",
    "thermos-protocol.js",
    "thermos.js",
    "transformation-protocol.js",
    "transformation.js",
    "validation.js",
    "vascularis.js",
    "vitalis.js",
    "world-locomotion.js",
    "vehicle-dynamics.js",
    "transmission.js",
    "suspension.js",
    "rolling-compaction.js",
    "rolling-state.js",
    "work-budget.js"
  ],
  "vendorFiles": [
    "LICENSE",
    "differentiatio.js",
    "earthwork.js",
    "kinematics.js",
    "materials.js",
    "matter.js",
    "numeric-kernel.js",
    "plugin.js",
    "spatial-matter.js",
    "vehicle-dynamics.js",
    "transmission.js",
    "suspension.js",
    "rolling-compaction.js",
    "rolling-state.js",
    "work-budget.js"
  ],
  "capabilities": [
    {"id":"vehicle-dynamics.stepCoupledVehicle","module":"vehicle-dynamics.js","symbol":"stepCoupledVehicle","kind":"transition","dependencies":["transmission.js","suspension.js","numeric-kernel.js","work-budget.js"]},
    {"id":"vehicle-dynamics.stepTerrainVehicle","module":"vehicle-dynamics.js","symbol":"stepTerrainVehicle","kind":"transition","dependencies":["transmission.js","suspension.js","numeric-kernel.js","work-budget.js"]},
    {"id":"transmission.stepTransmission","module":"transmission.js","symbol":"stepTransmission","kind":"transition","dependencies":["work-budget.js","numeric-kernel.js"]},
    {"id":"transmission.stepPlanarTransmission","module":"transmission.js","symbol":"stepPlanarTransmission","kind":"transition","dependencies":["work-budget.js","numeric-kernel.js"]},
    {"id":"transmission.evaluateAckermannSteering","module":"transmission.js","symbol":"evaluateAckermannSteering","kind":"query","dependencies":["work-budget.js","numeric-kernel.js"]},
    {"id":"spatial-matter.planColumnCompaction","module":"spatial-matter.js","symbol":"planColumnCompaction","kind":"query","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"spatial-matter.observeColumnGeometry","module":"spatial-matter.js","symbol":"observeColumnGeometry","kind":"query","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"rolling-compaction.planRollingCompaction","module":"rolling-compaction.js","symbol":"planRollingCompaction","kind":"query","dependencies":["spatial-matter.js","materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"rolling-compaction.planRollingPasses","module":"rolling-compaction.js","symbol":"planRollingPasses","kind":"query","dependencies":["spatial-matter.js","materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"rolling-state.createRollingState","module":"rolling-state.js","symbol":"createRollingState","kind":"state","dependencies":["kinematics.js","work-budget.js"]},
    {"id":"rolling-state.stepRollingState","module":"rolling-state.js","symbol":"stepRollingState","kind":"transition","dependencies":["kinematics.js","work-budget.js"]},
    {"id":"rolling-state.auditRollingState","module":"rolling-state.js","symbol":"auditRollingState","kind":"query","dependencies":["kinematics.js","work-budget.js"]},
    {"id":"kinematics.evaluateRollingMotion","module":"kinematics.js","symbol":"evaluateRollingMotion","kind":"query","dependencies":[]},
    {"id":"kinematics.screenPlanarWheelSupport","module":"kinematics.js","symbol":"screenPlanarWheelSupport","kind":"query","dependencies":[]},
    {"id":"suspension.evaluateSuspensionSupport","module":"suspension.js","symbol":"evaluateSuspensionSupport","kind":"query","dependencies":["numeric-kernel.js"]},
    {"id":"suspension.evaluateSuspensionDisplacement","module":"suspension.js","symbol":"evaluateSuspensionDisplacement","kind":"query","dependencies":["numeric-kernel.js"]},
    {"id":"suspension.stepSuspensionMidpoint","module":"suspension.js","symbol":"stepSuspensionMidpoint","kind":"transition","dependencies":["numeric-kernel.js"]},
    {"id":"suspension.stepSuspensionUnilateral","module":"suspension.js","symbol":"stepSuspensionUnilateral","kind":"transition","dependencies":["numeric-kernel.js"]},
    {"id":"suspension.initializeSuspensionInertia","module":"suspension.js","symbol":"initializeSuspensionInertia","kind":"query","dependencies":["numeric-kernel.js"]},
    {"id":"suspension.stepSuspensionInertia","module":"suspension.js","symbol":"stepSuspensionInertia","kind":"transition","dependencies":["numeric-kernel.js"]},
    {"id":"kinematics.evaluateRollingForce","module":"kinematics.js","symbol":"evaluateRollingForce","kind":"query","dependencies":[]},
    {"id":"kinematics.evaluateWheelLoads","module":"kinematics.js","symbol":"evaluateWheelLoads","kind":"query","dependencies":[]},
    {"id":"kinematics.evaluateRollingInterval","module":"kinematics.js","symbol":"evaluateRollingInterval","kind":"query","dependencies":[]},
    {"id":"spatial-matter.planUniformCompaction","module":"spatial-matter.js","symbol":"planUniformCompaction","kind":"query","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"materials.HydrosMaterials","module":"materials.js","symbol":"HydrosMaterials","kind":"registry","dependencies":["matter.js"]},
    {"id":"spatial-matter.createSpatialMatter","module":"spatial-matter.js","symbol":"createSpatialMatter","kind":"state","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"spatial-matter.stepSpatialMatter","module":"spatial-matter.js","symbol":"stepSpatialMatter","kind":"transition","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"spatial-matter.auditSpatialMatter","module":"spatial-matter.js","symbol":"auditSpatialMatter","kind":"query","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"spatial-matter.observeSpatialSlots","module":"spatial-matter.js","symbol":"observeSpatialSlots","kind":"query","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {"id":"spatial-matter.evaluateMixtureBond","module":"spatial-matter.js","symbol":"evaluateMixtureBond","kind":"query","dependencies":["materials.js","matter.js","differentiatio.js","work-budget.js"]},
    {
      "id": "kinematics.evaluateGroundSupport",
      "module": "kinematics.js",
      "symbol": "evaluateGroundSupport",
      "kind": "query",
      "dependencies": []
    },
    {
      "id": "earthwork.budgetEarthworkMass",
      "module": "earthwork.js",
      "symbol": "budgetEarthworkMass",
      "kind": "query",
      "dependencies": []
    },
    {
      "id": "earthwork.designGrade",
      "module": "earthwork.js",
      "symbol": "designGrade",
      "kind": "query",
      "dependencies": []
    },
    {
      "id": "earthwork.estimateEarthwork",
      "module": "earthwork.js",
      "symbol": "estimateEarthwork",
      "kind": "query",
      "dependencies": []
    },
    {
      "id": "kinematics.evaluateGroundPath",
      "module": "kinematics.js",
      "symbol": "evaluateGroundPath",
      "kind": "query",
      "dependencies": []
    },
    {
      "id": "numeric-kernel.scalarDot3",
      "module": "numeric-kernel.js",
      "symbol": "scalarDot3",
      "kind": "kernel",
      "dependencies": []
    },
    {
      "id": "numeric-kernel.packDirectionalJacobian",
      "module": "numeric-kernel.js",
      "symbol": "packDirectionalJacobian",
      "kind": "kernel",
      "dependencies": []
    },
    {
      "id": "numeric-kernel.wasmDot3Kernel",
      "module": "numeric-kernel.js",
      "symbol": "wasmDot3Kernel",
      "kind": "kernel",
      "dependencies": []
    }
  ]
});
const loaders=Object.freeze({
  "materials.js":()=>import("./materials.js"),
  "spatial-matter.js":()=>import("./spatial-matter.js"),
  "earthwork.js":()=>import("./earthwork.js"),
  "suspension.js":()=>import("./suspension.js"),
  "vehicle-dynamics.js":()=>import("./vehicle-dynamics.js"),
  "transmission.js":()=>import("./transmission.js"),
  "kinematics.js":()=>import("./kinematics.js"),
  "rolling-compaction.js":()=>import("./rolling-compaction.js"),
  "rolling-state.js":()=>import("./rolling-state.js"),
  "numeric-kernel.js":()=>import("./numeric-kernel.js")
});
const modules=new Map();
const capabilities=new Map(manifest.capabilities.map(row=>[row.id,row]));
export function listCapabilities(){return manifest.capabilities;}
export function listModules(){return manifest.modules;}
export async function loadCapability(id){
  const row=capabilities.get(id);
  if(!row)throw new RangeError('Unqualified capability: '+id);
  if(!modules.has(row.module)){
    const pending=loaders[row.module]();
    modules.set(row.module,pending);
    pending.catch(()=>{if(modules.get(row.module)===pending)modules.delete(row.module);});
  }
  const value=(await modules.get(row.module))[row.symbol];
  if(typeof value!=='function')throw new TypeError('Invalid callable export: '+id);
  return value;
}
