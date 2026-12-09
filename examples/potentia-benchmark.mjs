import {performance} from 'node:perf_hooks';
import {buildCompositeContactResponse as build,projectCompositeActuation as project,solveCompositeNormalImpact as impact} from '../composite-response.js';
const c={id:'a',normal:[1,0,0],heading:[0,1,0],pointColumns:[[1,0,0],[0,1,0]]};
const d={...c,id:'b',normal:[0,1,0],heading:[1,0,0]};
const h=build({massMatrix:[[2,1],[1,2]],contacts:[c,d]});
const redundant=build({massMatrix:[[1,0],[0,1]],contacts:[c,{...c,id:'repeat'}]});
const base={generalizedVelocity:[0,0],generalizedForceColumns:[[1,0],[0,1]],biasGeneralizedForce:[0,0],actionLower:[-10,-10],actionUpper:[10,10],targetVelocity:[1,1],velocityWeights:[1,1],commandWeights:[1/9,1/9],horizonS:1,minNormalVelocityMps:[0,0]};
const cases={
 free:()=>project(h,base),
 capped:()=>project(h,{...base,actionUpper:[1,1]}),
 redundant:()=>impact(redundant,{generalizedVelocity:[-1,0],maxNormalImpulseNs:[.5,.5]}),
 coupledImpact:()=>impact(h,{generalizedVelocity:[-1,-1],maxNormalImpulseNs:[3,3]})};
const results={node:process.version,iterations:1000,repetitions:5,cases:{}};
for(const [name,fn] of Object.entries(cases)){
 for(let i=0;i<100;i++)if(!fn().accepted)throw Error('refusal');
 const times=[];let last;
 for(let r=0;r<5;r++){const start=performance.now();for(let i=0;i<1000;i++)last=fn();times.push((performance.now()-start)*1000/1000);}
 times.sort((a,b)=>a-b);results.cases[name]={medianUs:times[2],allUs:times,activeSets:last.work.activeSets,singularSets:last.work.singularSets};
}
console.log(JSON.stringify(results,null,2));
