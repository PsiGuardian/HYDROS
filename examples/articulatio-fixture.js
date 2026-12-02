// ARTICULATIO: eight native motors in a serial bilateral mechanism.
import {cinematicaPort as cin,stabilitasPort as st} from '../index.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const body=(id,y,z,half,mass,fixed=false)=>({id,positionM:[0,y,z],shape:{kind:'box',halfM:half},massKg:mass,fixed,velocityMps:[0,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],friction:1,restitution:0});
export function createArticulatioFixture({sampleS=.004,workUJ=5e10,captureGain=.5,transferGain=.2,headingGain=.5,perturbationMps=0,aequilibrium=null,cohaerentia=null,directio=null,concordia=null,adaptatio=null,optimum=null,massScale=1,floorFriction=1,iterations=48}={}){
 const b=createStabilitasFixture({sampleS,steering:true,workUJ});
 const bodies=[body('floor',-.125,0,[100,.125,100],1,true),body('pelvis',.875,0,[.25,.125,.375],2)];
 for(const [i,z] of [-.1875,.1875].entries()){
  bodies.push(body('carriage'+i,.6875,z,[.125,.0625,.125],.25),body('upper'+i,.5,z,[.125,.125,.125],.5),body('yaw'+i,.3125,z,[.125,.0625,.125],.25),body('foot'+i,.125,z,[.125,.125,.125],1));
 }
 for(const x of bodies)if(!x.fixed){x.velocityMps[2]=perturbationMps;x.massKg*=massScale;}else x.friction=floorFriction;
 let m=cin.create({gravityMps2:[0,-10,0],bodies,actuators:[{body:'pelvis',maxForceN:400,maxTorqueNm:100,workUJ}]});
 const legs=[];
 for(let i=0;i<2;i++){
  const attach=(id,a,b,kind,axisWorld,min,max,maxMotorEffort)=>{m=cin.attachJoint(m,{id,a,b,kind,axisWorld,min,max,ownerBody:'pelvis',contactIndex:'centroid',limitTolerance:.005,maxAxisErrorRad:.1,maxGapM:.02,maxForceN:300,maxTorqueNm:100,maxMotorEffort});};
  attach('side'+i,'pelvis','carriage'+i,'slider',[0,0,1],-.08,.08,40);
  attach('hip'+i,'carriage'+i,'upper'+i,'slider',[1,0,0],-.08,.08,80);
  attach('turn'+i,'upper'+i,'yaw'+i,'hinge',[0,1,0],-.3,.3,30);
  attach('leg'+i,'yaw'+i,'foot'+i,'slider',[0,1,0],-.08,0,80);
  legs.push({lateral:{jointId:'side'+i,kp:500,kd:30,activationCostW:.1},yaw:{jointId:'turn'+i,kp:20,kd:4,activationCostW:.1}});
 }
 return st.create(m,{...b.event.profile,iterations},{...b.config,homoeostasis:{legs,captureGain,transferGain,headingGain,maxLateralTargetM:.03,maxYawRad:.1,...(aequilibrium?{aequilibrium}:{}),...(cohaerentia?{cohaerentia}:{}),...(directio?{directio}:{}),...(concordia?{concordia}:{}),...(adaptatio?{adaptatio}:{}),...(optimum?{optimum}:{})}});
}
