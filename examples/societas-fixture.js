import {cinematicaPort as cin,stabilitasPort as st,societasPort as soc} from '../index.js';
import {createArticulatioFixture} from './articulatio-fixture.js';
export function createSocietasFixture({count=2,spacing=1.6,populationProfile=undefined,iterationsByMember=null}={}){
 const s=createArticulatioFixture({aequilibrium:{stanceYawScale:.25}}),m=s.event.mechanics,bodies=[m.bodies.find(b=>b.fixed)],actuators=[],members=[];
 for(let i=0;i<count;i++){
  const id='g'+i,p=x=>id+'/'+x,z=populationProfile==='scala-v1'?(i%16-7.5)*spacing:(i-(count-1)/2)*spacing,x=populationProfile==='scala-v1'?Math.floor(i/16)*spacing:0,bs=m.bodies.filter(b=>!b.fixed).map(b=>({...b,id:p(b.id),positionM:[b.positionM[0]+x,b.positionM[1],b.positionM[2]+z]}));
  bodies.push(...bs);actuators.push({body:p('pelvis'),maxForceN:400,maxTorqueNm:100,workUJ:5e10});
  const track=t=>({...t,jointId:p(t.jointId)}),profile={...s.event.profile,iterations:iterationsByMember?.[i]??s.event.profile.iterations,feet:s.event.profile.feet.map(p),legs:s.event.profile.legs.map(l=>({...l,footId:p(l.footId),advance:track(l.advance),lift:track(l.lift)}))},k=s.config.homoeostasis,config={...s.config,headingBodyId:p(s.config.headingBodyId),homoeostasis:{...k,legs:k.legs.map(l=>({lateral:track(l.lateral),yaw:track(l.yaw)}))}};
  members.push({id,bodyIds:bs.map(b=>b.id),profile,config});
 }
 let w=cin.create({gravityMps2:m.gravityMps2,bodies,actuators,...(populationProfile?{populationProfile}:{})});
 if(populationProfile==='scala-v1'){
  // Translation of an already native-validated mechanism preserves local anchors/axes.
  w={...w,joints:members.flatMap(g=>m.joints.map(j=>{const p=x=>g.id+'/'+x;return {...j,id:p(j.id),a:p(j.a),b:p(j.b),ownerBody:p(j.ownerBody)};}))};cin.observe(w);
 }else for(const g of members)for(const j of m.joints){const p=x=>g.id+'/'+x;w=cin.attachJoint(w,{...j,id:p(j.id),a:p(j.a),b:p(j.b),ownerBody:p(j.ownerBody),axisWorld:j.axisALocal,contactIndex:'centroid'});}
 return soc.create(w,members.map(g=>{const ids=new Set(g.bodyIds),scope={...w,bodies:w.bodies.filter(b=>b.fixed||ids.has(b.id)),joints:w.joints.filter(j=>ids.has(j.a)),actuators:w.actuators.filter(a=>ids.has(a.body)),cache:[]};return {id:g.id,bodyIds:g.bodyIds,state:st.create(scope,g.profile,g.config)};}));
}
