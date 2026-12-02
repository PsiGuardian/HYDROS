// Independent five-body articulated chains in one native mechanical world.
// Explicit finite fixture, not a population controller or anatomical model.
import {createStabilitasFixture} from './stabilitas-fixture.js';
import {cinematicaPort as p} from '../cinematica.js';
export function createCompilerPopulation(count){
 if(!Number.isInteger(count)||count<1||count>8)throw RangeError('population fixture cap');
 const m=createStabilitasFixture().event.mechanics,s=structuredClone(m),floor=s.bodies.find(b=>b.fixed);
 floor.shape.halfM=[10,floor.shape.halfM[1],10];s.bodies=[floor];s.joints=[];s.actuators=[];
 for(let i=0;i<count;i++){
  const rename=id=>'o'+i+'-'+id,dx=(i%4)*1.5,dz=Math.floor(i/4)*1.5;
  s.bodies.push(...m.bodies.filter(b=>!b.fixed).map(b=>({...structuredClone(b),id:rename(b.id),positionM:[b.positionM[0]+dx,b.positionM[1],b.positionM[2]+dz]})));
  s.joints.push(...m.joints.map(j=>({...structuredClone(j),id:rename(j.id),a:rename(j.a),b:rename(j.b),ownerBody:rename(j.ownerBody)})));
  s.actuators.push(...m.actuators.map(a=>({...a,body:rename(a.body)})));
 }
 const options={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,compiled:true,islands:true,exactSleep:false,topology:p.compileTopology(s),contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
 return {state:s,options};
}
