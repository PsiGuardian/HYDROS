// Unified experimental contact world. Reuses persistent solver and linear CCD.
import {createPersistentRigidWorld,stepPersistentRigidWorld,createConvexPersistentWorld,convexWorldManifold} from './rigid-contact.js';
import {linearTimeOfImpact} from './linear-ccd.js';
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS HYBRID: '+msg);};
export function createHybridWorld(config){
 const s=createPersistentRigidWorld(config);req(s.bodies.length<=128,'body cap');return {...s,version:3};
}
export function stepHybridWorld(state,options={}){
 req(state?.version===3&&Array.isArray(state.bodies)&&state.bodies.length<=128,'state or body cap');
 const {skinM=1e-4,maxSteps=4096,...solver}=options;
 req(Number.isFinite(skinM)&&skinM>=1e-6&&skinM<=.001&&Number.isInteger(maxSteps)&&maxSteps>=1&&maxSteps<=4096,'sweep options');
 const out=stepPersistentRigidWorld({...state,version:2},solver,{skinM,maxSteps,query:linearTimeOfImpact});
 return {state:{...out.state,version:3},report:out.report};
}
export const hybridWorldPort=Object.freeze({version:3,create:createHybridWorld,step:stepHybridWorld});

// v4 is opt-in; legacy v3 still admits sphere/cuboid bodies only.
// JSON has no negative zero. Normalize the public v4 state at its boundary.
function canonicalV4(state){return JSON.parse(JSON.stringify({...state,version:4}));}
export function createConvexHybridWorld(config){req(config.populationProfile===undefined||['multitudo-v1','scala-v1'].includes(config.populationProfile),'population profile');const s=createConvexPersistentWorld(config);req(s.bodies.length<=(config.populationProfile==='scala-v1'?1280:config.populationProfile==='multitudo-v1'?320:128),'body cap');return canonicalV4(s);}
export function stepConvexHybridWorld(state,options={}){req(state?.version===4&&Array.isArray(state.bodies)&&state.bodies.length<=(state.populationProfile==='scala-v1'?1280:state.populationProfile==='multitudo-v1'?320:128),'state or body cap');const {skinM=1e-4,maxSteps=4096,...solver}=options;req(Number.isFinite(skinM)&&skinM>=1e-6&&skinM<=.001&&Number.isInteger(maxSteps)&&maxSteps>=1&&maxSteps<=4096,'sweep options');const out=stepPersistentRigidWorld({...state,version:2},solver,{skinM,maxSteps,query:linearTimeOfImpact,convex:true});return {state:canonicalV4(out.state),report:out.report};}
export const convexHybridWorldPort=Object.freeze({version:4,create:createConvexHybridWorld,step:stepConvexHybridWorld,manifold:convexWorldManifold});
