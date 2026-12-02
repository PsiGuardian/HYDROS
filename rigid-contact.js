// CONTACT oriented primitives: independent SI rigid-body geometry and impulse port.
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS RIGID: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,n=3,l=-1e6,h=1e6)=>Array.isArray(x)&&x.length===n&&Array.from(x).every(v=>num(v,l,h));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a),unit=a=>mul(a,1/norm(a)),zero=()=>[0,0,0];
const axes=[[1,0,0],[0,1,0],[0,0,1]];
// Unit quaternion [w,x,y,z], body to world.
function rotate(q,v){const u=q.slice(1),t=mul(cross(u,v),2);return add(v,add(mul(t,q[0]),cross(u,t)));}
function qmul(a,b){return [a[0]*b[0]-dot(a.slice(1),b.slice(1)),...add(add(mul(a.slice(1),b[0]),mul(b.slice(1),a[0])),cross(a.slice(1),b.slice(1)))];}
function normalize(b){
 check(b&&typeof b.id==='string'&&b.id.length>0&&b.id.length<=128&&typeof b.fixed==='boolean','identity');
 check(num(b.massKg,1e-4,1e6)&&vec(b.positionM)&&vec(b.velocityMps,3,-1e3,1e3)&&vec(b.angularMomentum,3,-1e9,1e9),'body');
 check(vec(b.orientation,4,-1,1)&&Math.abs(norm(b.orientation)-1)<=1e-9,'unit quaternion');
 check(!b.fixed||(norm(b.velocityMps)===0&&norm(b.angularMomentum)===0),'fixed velocity');
 let shape;if(b.shape?.kind==='sphere'){check(num(b.shape.radiusM,.001,100),'radius');shape={kind:'sphere',radiusM:b.shape.radiusM};}
 else{check(b.shape?.kind==='box'&&vec(b.shape.halfM,3,.001,100),'shape');shape={kind:'box',halfM:b.shape.halfM.slice()};}
 return {id:b.id,fixed:b.fixed,massKg:b.massKg,positionM:b.positionM.slice(),velocityMps:b.velocityMps.slice(),angularMomentum:b.angularMomentum.slice(),orientation:unit(b.orientation),shape};
}
function inertia(b){if(b.shape.kind==='sphere')return axes.map(()=>.4*b.massKg*b.shape.radiusM**2);const h=b.shape.halfM;return h.map((_,i)=>b.massKg*(h[(i+1)%3]**2+h[(i+2)%3]**2)/3);}
function inverseI(b,v){if(b.fixed)return zero();const ax=axes.map(a=>rotate(b.orientation,a)),I=inertia(b);return ax.reduce((s,a,i)=>add(s,mul(a,dot(a,v)/I[i])),zero());}
function omega(b){return inverseI(b,b.angularMomentum);}
function energy(b){return b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*dot(b.angularMomentum,omega(b));}
function support(b,n){if(b.shape.kind==='sphere')return add(b.positionM,mul(n,b.shape.radiusM));return axes.map(a=>rotate(b.orientation,a)).reduce((p,a,i)=>{const s=dot(n,a);return add(p,mul(a,Math.abs(s)<1e-10?0:Math.sign(s)*b.shape.halfM[i]));},b.positionM.slice());}
function radius(b,n){if(b.shape.kind==='sphere')return b.shape.radiusM;return axes.reduce((s,a,i)=>s+b.shape.halfM[i]*Math.abs(dot(n,rotate(b.orientation,a))),0);}
function geometry(a,b){
 const d=sub(b.positionM,a.positionM);
 if(a.shape.kind==='sphere'&&b.shape.kind==='sphere'){const l=norm(d),depth=a.shape.radiusM+b.shape.radiusM-l;if(depth<0)return null;check(l>1e-12,'coincident spheres');const n=unit(d);return {normal:n,depthM:depth,pointM:mul(add(support(a,n),support(b,mul(n,-1))),.5)};}
 if(a.shape.kind==='box'&&b.shape.kind==='sphere'){const c=geometry(b,a);return c&&{...c,normal:mul(c.normal,-1)};}
 if(a.shape.kind==='sphere'){
  const ax=axes.map(v=>rotate(b.orientation,v)),rel=sub(a.positionM,b.positionM);
  const closest=ax.reduce((s,v,i)=>add(s,mul(v,Math.max(-b.shape.halfM[i],Math.min(b.shape.halfM[i],dot(rel,v))))),b.positionM.slice());
  const diff=sub(closest,a.positionM),l=norm(diff);if(l>a.shape.radiusM)return null;check(l>1e-12,'sphere centre inside box');const n=unit(diff);return {normal:n,depthM:a.shape.radiusM-l,pointM:mul(add(support(a,n),closest),.5)};
 }
 const aa=axes.map(v=>rotate(a.orientation,v)),bb=axes.map(v=>rotate(b.orientation,v));
 const candidates=[...aa,...bb,...aa.flatMap(x=>bb.map(y=>cross(x,y)))];let best=null;
 for(const x of candidates){if(norm(x)<1e-10)continue;let n=unit(x);if(dot(d,n)<0)n=mul(n,-1);const depth=radius(a,n)+radius(b,n)-dot(d,n);if(depth<0)return null;if(!best||depth<best.depthM)best={normal:n,depthM:depth};}
 check(best,'SAT axis');return {...best,pointM:mul(add(support(a,best.normal),support(b,mul(best.normal,-1))),.5)};
}
export function rigidGeometry(a,b){a=normalize(a);b=normalize(b);check(a.id!==b.id,'duplicate');return geometry(a,b);}
export function rigidInertia(body){const b=normalize(body),principal=inertia(b),ax=axes.map(v=>rotate(b.orientation,v));return {principalKgM2:principal,worldKgM2:axes.map((_,i)=>axes.map((_,j)=>ax.reduce((s,a,k)=>s+principal[k]*a[i]*a[j],0))),angularRadps:omega(b)};}
function effective(a,b,ra,rb,n){const x=cross(ra,n),y=cross(rb,n);return (a.fixed?0:1/a.massKg)+(b.fixed?0:1/b.massKg)+dot(x,inverseI(a,x))+dot(y,inverseI(b,y));}
function apply(b,r,j){if(b.fixed)return b;return {...b,velocityMps:add(b.velocityMps,mul(j,1/b.massKg)),angularMomentum:add(b.angularMomentum,cross(r,j))};}
function relative(a,b,ra,rb){return sub(add(b.velocityMps,cross(omega(b),rb)),add(a.velocityMps,cross(omega(a),ra)));}
export function rigidImpact(first,second,{restitution=0,friction=0,maxDepthM=.001}={}){
 let a=normalize(first),b=normalize(second);check(a.id!==b.id&&!(a.fixed&&b.fixed),'pair');
 check(num(restitution,0,1)&&num(friction,0,2)&&num(maxDepthM,0,.1),'policy');
 const c=geometry(a,b),before=energy(a)+energy(b);
 const refuse=reason=>({accepted:false,reason,bodies:[a,b],contact:c,kineticBeforeJ:before,kineticAfterJ:before,impulseNs:zero()});
 if(!c)return refuse('separated');if(c.depthM>maxDepthM)return refuse('penetration');
 const n=c.normal,ra=sub(c.pointM,a.positionM),rb=sub(c.pointM,b.positionM),vn=dot(relative(a,b,ra,rb),n);
 if(vn>=0)return refuse('not-approaching');
 const jn=-(1+restitution)*vn/effective(a,b,ra,rb,n),j=mul(n,jn);
 a=apply(a,ra,mul(j,-1));b=apply(b,rb,j);
 // Tangential impulse uses post-normal relative velocity; the non-diagonal effective mass can couple normal/tangent.
 const v=relative(a,b,ra,rb),t=sub(v,mul(n,dot(v,n))),speed=norm(t);let jt=zero();
 if(speed>1e-12){const u=unit(t);jt=mul(u,-Math.min(friction*jn,speed/effective(a,b,ra,rb,u)));a=apply(a,ra,mul(jt,-1));b=apply(b,rb,jt);}
 normalize(a);normalize(b);const after=energy(a)+energy(b);
 return {accepted:true,reason:null,bodies:[a,b],contact:c,kineticBeforeJ:before,kineticAfterJ:after,kineticLossJ:before-after,impulseNs:add(j,jt),normalImpulseNs:jn,tangentialImpulseNs:norm(jt),normalVelocityAfterMps:dot(relative(a,b,ra,rb),n)};
}
export function rigidFreeStep(body,durationS,gravityMps2=[0,0,0]){
 const b=normalize(body);check(num(durationS,1e-8,1)&&vec(gravityMps2,3,-100,100),'step');
 if(b.fixed)return {body:b,rotationalEnergyDriftJ:0};
 const w=omega(b),angle=norm(w)*durationS;check(angle<=.05,'angular step guard');
 const q=angle===0?[1,0,0,0]:[Math.cos(angle/2),...mul(unit(w),Math.sin(angle/2))];
 const next={...b,orientation:unit(qmul(q,b.orientation)),positionM:add(b.positionM,add(mul(b.velocityMps,durationS),mul(gravityMps2,.5*durationS**2))),velocityMps:add(b.velocityMps,mul(gravityMps2,durationS))};
 normalize(next);return {body:next,rotationalEnergyDriftJ:.5*(dot(b.angularMomentum,omega(next))-dot(b.angularMomentum,w))};
}
export const rigidContactPort=Object.freeze({version:1,geometry:rigidGeometry,inertia:rigidInertia,impact:rigidImpact,freeStep:rigidFreeStep});
