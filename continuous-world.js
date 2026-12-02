// Event-driven bounded 3D world: mobile homogeneous spheres and fixed spheres/cuboids.
// Zero gravity only. No rotating cuboid, persistent-load or simultaneous-impact guarantee.
import {createRigidWorld,rigidInertia} from './rigid-contact.js';
import {linearTimeOfImpact} from './linear-ccd.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS CONTINUOUS WORLD: '+m)};
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=x=>Math.hypot(...x),zero=()=>[0,0,0];
const axes=[[1,0,0],[0,1,0],[0,0,1]],tol=1e-8,veps=1e-9;
function rotate(q,v){const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));}
const inv=b=>b.fixed?0:1/b.massKg,invI=b=>b.fixed?0:2.5/(b.massKg*b.shape.radiusM**2);
const omega=b=>mul(b.angularMomentum,invI(b));
function pairGeometry(a,b){
 if(a.shape.kind==='sphere'&&b.shape.kind==='sphere'){
  const d=sub(b.positionM,a.positionM),l=norm(d);req(l>1e-12,'coincident sphere centres');const n=mul(d,1/l);
  return {gap:l-a.shape.radiusM-b.shape.radiusM,n,p:add(a.positionM,mul(n,(l+a.shape.radiusM-b.shape.radiusM)/2))};
 }
 if(a.shape.kind==='box'){const c=pairGeometry(b,a);return {...c,n:mul(c.n,-1)};}
 const d=sub(a.positionM,b.positionM),ax=axes.map(v=>rotate(b.orientation,v));
 const q=ax.reduce((s,v,i)=>add(s,mul(v,Math.max(-b.shape.halfM[i],Math.min(b.shape.halfM[i],dot(d,v))))),b.positionM.slice());
 const delta=sub(q,a.positionM),l=norm(delta);req(l>1e-12,'sphere centre inside obstacle');
 const n=mul(delta,1/l);return {gap:l-a.shape.radiusM,n,p:mul(add(q,add(a.positionM,mul(n,a.shape.radiusM))),.5)};
}
function contact(a,b,c){const ra=sub(c.p,a.positionM),rb=sub(c.p,b.positionM),u=sub(add(b.velocityMps,cross(omega(b),rb)),add(a.velocityMps,cross(omega(a),ra)));return {ra,rb,u,vn:dot(u,c.n)};}
function kinetic(b){return b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*invI(b)*dot(b.angularMomentum,b.angularMomentum);}
function momentum(bs){return bs.reduce((p,b)=>b.fixed?p:add(p,mul(b.velocityMps,b.massKg)),zero());}
function angular(bs){return bs.reduce((p,b)=>b.fixed?p:add(p,add(b.angularMomentum,cross(b.positionM,mul(b.velocityMps,b.massKg)))),zero());}
function impulse(b,r,j){if(b.fixed)return b;return {...b,velocityMps:add(b.velocityMps,mul(j,inv(b))),angularMomentum:add(b.angularMomentum,cross(r,j))};}
function resolve(a,b,c){
 req(Math.abs(c.gap)<=tol,'impact geometry outside tolerance');
 const {ra,rb,u,vn}=contact(a,b,c);if(vn>=-veps)return null;
 const e=Math.min(a.restitution,b.restitution),mu=Math.sqrt(a.friction*b.friction),k=inv(a)+inv(b);
 const jn=-(1+e)*vn/k,t=sub(u,mul(c.n,vn)),speed=norm(t),kt=k+dot(ra,ra)*invI(a)+dot(rb,rb)*invI(b);
 const jt=Math.min(speed/kt,mu*jn),j=add(mul(c.n,jn),speed>0?mul(t,-jt/speed):zero());
 const aa=impulse(a,ra,mul(j,-1)),bb=impulse(b,rb,j);
 const loss=.5*(1-e*e)*vn*vn/k+jt*(speed-.5*kt*jt);
 const delta=kinetic(aa)+kinetic(bb)-kinetic(a)-kinetic(b);
 req(Math.abs(delta+loss)<=1e-8*Math.max(1,kinetic(a)+kinetic(b)),'impact energy residual');
 const reaction=a.fixed?mul(j,-1):b.fixed?j:zero();
 return {a:aa,b:bb,impulseNs:j,expectedLossJ:loss,fixedReactionNs:reaction,fixedReactionAngularKgM2ps:cross(c.p,reaction)};
}
function flight(b,t){
 if(b.fixed)return b;const w=omega(b),angle=norm(w)*t;req(Number.isFinite(angle)&&angle<=1e8,'angular range');
 const q=b.orientation;let orientation=q.slice();if(angle>0){const s=mul(w,Math.sin(angle/2)/norm(w)),c=Math.cos(angle/2),u=q.slice(1);orientation=[c*q[0]-dot(s,u),...add(add(mul(u,c),mul(s,q[0])),cross(s,u))];orientation=mul(orientation,1/norm(orientation));}
 const next={...b,positionM:add(b.positionM,mul(b.velocityMps,t)),orientation};rigidInertia(next);return next;
}
export function createContinuousWorld(config){
 const s=createRigidWorld(config);req(s.bodies.length<=128&&s.gravityMps2.every(x=>x===0),'bounded zero gravity world');
 req(s.bodies.every(b=>b.fixed||b.shape.kind==='sphere'),'mobile spheres only');return s;
}
export function stepContinuousWorld(state,{durationS,maxEvents=128}={}){
 req(state?.version===1&&Number.isFinite(state.timeS)&&state.timeS>=0&&state.timeS<=1e9,'state');
 req(Number.isFinite(durationS)&&durationS>=1e-8&&durationS<=1&&Number.isInteger(maxEvents)&&maxEvents>=1&&maxEvents<=512,'options');
 const s=createContinuousWorld(state),end=state.timeS+durationS;req(end>state.timeS&&end<=1e9,'clock');
 let remaining=durationS,elapsed=0,work=0,events=[],loss=0,reaction=zero(),reactionAngular=zero();
 const before=s.bodies.reduce((n,b)=>n+kinetic(b),0),p0=momentum(s.bodies),l0=angular(s.bodies);
 const scan=()=>{let first=null;for(let i=0;i<s.bodies.length;i++)for(let j=i+1;j<s.bodies.length;j++){
  const a=s.bodies[i],b=s.bodies[j];if(a.fixed&&b.fixed)continue;req(++work<=2000000,'work cap');
  const c=pairGeometry(a,b);req(c.gap>=-tol,'penetration beyond tolerance');
  let t;if(c.gap<=tol){if(contact(a,b,c).vn>=-veps)continue;t=0;}
  else{const hit=linearTimeOfImpact(a,b,remaining);if(hit.status==='clear')continue;t=hit.timeS;}
  if(first===null||t<first.t)first={i,j,t};
 }return first;};
 while(remaining>0){
  const first=scan();
  if(!first){s.bodies=s.bodies.map(b=>flight(b,remaining));elapsed+=remaining;remaining=0;break;}
  req(events.length<maxEvents,'event cap');
  const t=first.t;req(t>=0&&t<=remaining,'impact time');
  if(t>0){s.bodies=s.bodies.map(b=>flight(b,t));elapsed+=t;remaining=Math.max(0,durationS-elapsed);}
  const {i,j}=first,a=s.bodies[i],b=s.bodies[j],c=pairGeometry(a,b);
  const out=resolve(a,b,c);
  if(out){s.bodies[i]=out.a;s.bodies[j]=out.b;loss+=out.expectedLossJ;reaction=add(reaction,out.fixedReactionNs);reactionAngular=add(reactionAngular,out.fixedReactionAngularKgM2ps);}
  else req(t>0,'unresolved zero-time contact');
  events.push({timeS:elapsed,a:a.id,b:b.id,kind:out?'impact':'grazing',impulseNs:out?.impulseNs??zero()});
 }
 // Check the final admitted state independently of the event search.
 for(let i=0;i<s.bodies.length;i++)for(let j=i+1;j<s.bodies.length;j++){const a=s.bodies[i],b=s.bodies[j];if(!a.fixed||!b.fixed)req(pairGeometry(a,b).gap>=-tol,'final penetration');}
 const result=createContinuousWorld(s);result.timeS=end;
 const after=result.bodies.reduce((n,b)=>n+kinetic(b),0);
 return {state:result,report:{events,work,expectedLossJ:loss,kineticBeforeJ:before,kineticAfterJ:after,energyResidualJ:after-before+loss,fixedReactionNs:reaction,fixedReactionAngularKgM2ps:reactionAngular,momentumResidualKgMps:add(sub(momentum(result.bodies),p0),reaction),angularResidualKgM2ps:add(sub(angular(result.bodies),l0),reactionAngular)}};
}
export const continuousWorldPort=Object.freeze({version:1,create:createContinuousWorld,step:stepContinuousWorld});
