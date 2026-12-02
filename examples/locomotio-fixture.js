// Experimental bilateral telescopic chain; geometry is an explicit test fixture, not anatomy.
import {cinematicaPort as cin} from '../cinematica.js';
import {locomotioPort as loc} from '../locomotio.js';
const z=[0,0,0],body=(id,pos,half,mass=1,fixed=false,friction=.8)=>({id,positionM:pos,shape:{kind:'box',halfM:half},massKg:mass,fixed,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction,restitution:0});
export function createBilateralFixture({floorFriction=1,workUJ=1e8,sampleS=.004,cycleSteps=50}={}){
 let s=cin.create({gravityMps2:[0,-10,0],bodies:[body('floor',[0,-.125,0],[2,.125,2],1,true,floorFriction),body('pelvis',[0,.625,0],[.25,.125,.375],2),...[-.1875,.1875].flatMap((z,i)=>[body('upper'+i,[0,.375,z],[.125,.125,.125]),body('foot'+i,[0,.125,z],[.125,.125,.125])])],actuators:[{body:'pelvis',maxForceN:400,maxTorqueNm:100,workUJ}]});
 const tracks=[];for(let i=0;i<2;i++)for(const type of ['hip','leg']){
  const hip=type==='hip',id=type+i;
  s=cin.attachJoint(s,{id,a:hip?'pelvis':'upper'+i,b:hip?'upper'+i:'foot'+i,ownerBody:'pelvis',kind:'slider',contactIndex:'centroid',axisWorld:hip?[1,0,0]:[0,1,0],min:-.08,max:hip?.08:0,limitTolerance:.005,maxAxisErrorRad:.1,maxGapM:.02,maxForceN:300,maxTorqueNm:100,maxMotorEffort:80});
  tracks.push({jointId:id,offset:hip?0:-.025,amplitude:.02,phaseTurns:(i*.5+(hip?.75:.5))%1,kp:hip?400:1000,kd:30,activationCostW:.1});
 }
 return loc.create(s,{cycleSteps,sampleS,actuationSteps:2,iterations:48,skinM:.001,feet:['foot0','foot1'],tracks});
}
export function runBilateralFixture(options={},cycles=2){
 let s=createBilateralFixture(options),start=loc.observe(s),paid=0,activation=0,mechanical=0,dominant=[0,0],loadNs=[0,0],maxMomentumResidual=0,maxClosureJ=0,maxGapM=0;
 for(let k=0;k<cycles*s.profile.cycleSteps;k++){const o=loc.step(s),r=o.receipt;s=o.state;paid+=r.workUJ;activation+=r.activationUJ;mechanical+=r.mechanicalWorkUJ;maxMomentumResidual=Math.max(maxMomentumResidual,Math.hypot(...r.momentumResidualKgMps));maxClosureJ=Math.max(maxClosureJ,Math.abs(r.solver.closureJ));for(let i=0;i<2;i++){const f=r.feet[i];loadNs[i]+=f.impulseNs[1];if(f.impulseNs[1]>1.2*r.feet[1-i].impulseNs[1])dominant[i]++;}maxGapM=Math.max(maxGapM,...loc.observe(s).joints.map(j=>j.transverseGapM));}
 const end=loc.observe(s);return {state:s,report:{cycles,steps:s.tick,physicalTimeS:end.physicalTimeS,displacementM:end.centreOfMassM.map((x,i)=>x-start.centreOfMassM[i]),paidUJ:paid,activationUJ:activation,mechanicalUJ:mechanical,dominantSteps:dominant,loadNs,maxMomentumResidual,maxClosureJ,maxGapM}};
}
