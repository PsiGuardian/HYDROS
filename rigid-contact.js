import {packNativeConstraints,solvePackedConstraints,unpackNativeConstraints,scanNativeAabbs,nativeFlightAvailable,advanceNativeFlight,packedGripAvailable,continuumBoxSat,continuumClipFace,continuumProjectPair,continuumBatchBoxSat} from './nucleus-kernel.js';
import {scalarDot3,wasmDot3Kernel,packDirectionalJacobian,solveSmallLinear} from './numeric-kernel.js';
import {convexData,prepareConvex,convexInverseI,convexRadius,convexPair} from './convex-world-geometry.js';
// CONTACT oriented primitives: independent SI rigid-body geometry and impulse port.
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS RIGID: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,n=3,l=-1e6,h=1e6)=>Array.isArray(x)&&x.length===n&&Array.from(x).every(v=>num(v,l,h));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s);
let numericScope=null;
const dot=(a,b)=>numericScope&&a.length===3&&b.length===3?(numericScope.wasm?numericScope.wasm(a[0],a[1],a[2],b[0],b[1],b[2]):scalarDot3(a,b)):a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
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
// Private transaction-local cache; orientations are replaced rather than mutated
// by the native integrator. Never cache public mutable input objects across calls.
let inertiaScope=null;
// Axes are immutable during each private orientation's lifetime.
let acceleratorScope=null;
// Explicit, private bounded cache: no mutable public geometry is trusted.
const continuumContexts=new WeakMap();
export function createContinuumContext(){const handle=Object.freeze({version:1});continuumContexts.set(handle,new Map());return handle;}
export function checkContinuumContext(handle){check(handle===null||continuumContexts.has(handle),'continuum context');}
const exactArray=(a,b)=>a.length===b.length&&a.every((x,i)=>Object.is(x,b[i]));
function continuumEntry(b){
 const s=acceleratorScope,cache=s?.context;if(!cache||b[convexData])return null;
 let e=cache.get(b.id);if(!e){if(cache.size>=128)cache.delete(cache.keys().next().value);e={};cache.set(b.id,e);}
 return e;
}
function continuumAxes(b){
 const s=acceleratorScope,e=continuumEntry(b);if(!e)return axes.map(v=>rotate(b.orientation,v));
 if(e.q&&exactArray(e.q,b.orientation)){s.persistentAxisHits++;return e.ax;}
 if(e.q)s.axisInvalidations++;
 e.q=b.orientation.slice();e.ax=axes.map(v=>rotate(b.orientation,v));return e.ax;
}
function continuumInertia(b){
 const s=acceleratorScope,e=continuumEntry(b);if(!e)return inertia(b);
 const dimensions=b.shape.kind==='sphere'?[b.shape.radiusM]:b.shape.halfM;
 if(e.kind===b.shape.kind&&Object.is(e.mass,b.massKg)&&e.dimensions&&exactArray(e.dimensions,dimensions)){s.persistentInertiaHits++;return e.I;}
 if(e.I)s.inertiaInvalidations++;
 e.kind=b.shape.kind;e.mass=b.massKg;e.dimensions=dimensions.slice();e.I=inertia(b);return e.I;
}
function bodyAxes(b){if(!acceleratorScope)return axes.map(v=>rotate(b.orientation,v));let a=acceleratorScope.axes.get(b.orientation);if(!a){a=continuumAxes(b);acceleratorScope.axes.set(b.orientation,a);acceleratorScope.axisMisses++;}else acceleratorScope.axisHits++;return a;}
function primitiveFrame(b){
 if(!inertiaScope)return {ax:axes.map(a=>rotate(b.orientation,a)),I:inertia(b)};
 let byShape=inertiaScope.frames.get(b.orientation);if(!byShape){byShape=new WeakMap();inertiaScope.frames.set(b.orientation,byShape);}
 let f=byShape.get(b.shape);if(f&&f.massKg===b.massKg){inertiaScope.hits++;return f;}
 f={ax:acceleratorScope?.continuum?bodyAxes(b):axes.map(a=>rotate(b.orientation,a)),I:acceleratorScope?.continuum?continuumInertia(b):inertia(b),massKg:b.massKg};byShape.set(b.shape,f);inertiaScope.misses++;return f;
}
function inverseI(b,v){if(b.fixed)return zero();if(b[convexData])return convexInverseI(b,v);const {ax,I}=primitiveFrame(b);if(numericScope){const p=dot(ax[0],v)/I[0],q=dot(ax[1],v)/I[1],t=dot(ax[2],v)/I[2];return [0,1,2].map(i=>((0+ax[0][i]*p)+ax[1][i]*q)+ax[2][i]*t);}return ax.reduce((s,a,i)=>add(s,mul(a,dot(a,v)/I[i])),zero());}
function omega(b){return inverseI(b,b.angularMomentum);}
function energy(b){return b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*dot(b.angularMomentum,omega(b));}
function support(b,n){if(b.shape.kind==='sphere')return add(b.positionM,mul(n,b.shape.radiusM));return bodyAxes(b).reduce((p,a,i)=>{const s=dot(n,a);return add(p,mul(a,Math.abs(s)<1e-10?0:Math.sign(s)*b.shape.halfM[i]));},b.positionM.slice());}
function radius(b,n){if(b[convexData])return convexRadius(b,n);if(b.shape.kind==='sphere')return b.shape.radiusM;if(acceleratorScope){const a=bodyAxes(b),h=b.shape.halfM;return ((0+h[0]*Math.abs(dot(n,a[0])))+h[1]*Math.abs(dot(n,a[1])))+h[2]*Math.abs(dot(n,a[2]));}return axes.reduce((s,a,i)=>s+b.shape.halfM[i]*Math.abs(dot(n,rotate(b.orientation,a))),0);}
function geometry(a,b,precomputed=null){
 const d=sub(b.positionM,a.positionM);
 if(a.shape.kind==='sphere'&&b.shape.kind==='sphere'){const l=norm(d),depth=a.shape.radiusM+b.shape.radiusM-l;if(depth<0)return null;check(l>1e-12,'coincident spheres');const n=unit(d);return {normal:n,depthM:depth,pointM:mul(add(support(a,n),support(b,mul(n,-1))),.5)};}
 if(a.shape.kind==='box'&&b.shape.kind==='sphere'){const c=geometry(b,a);return c&&{...c,normal:mul(c.normal,-1)};}
 if(a.shape.kind==='sphere'){
  const ax=bodyAxes(b),rel=sub(a.positionM,b.positionM);
  const closest=ax.reduce((s,v,i)=>add(s,mul(v,Math.max(-b.shape.halfM[i],Math.min(b.shape.halfM[i],dot(rel,v))))),b.positionM.slice());
  const diff=sub(closest,a.positionM),l=norm(diff);if(l>a.shape.radiusM)return null;check(l>1e-12,'sphere centre inside box');const n=unit(diff);return {normal:n,depthM:a.shape.radiusM-l,pointM:mul(add(support(a,n),closest),.5)};
 }
 if(precomputed){if(!precomputed.hit)return null;const n=precomputed.normal;return {normal:n,depthM:precomputed.value,pointM:mul(add(support(a,n),support(b,mul(n,-1))),.5)};}
 const aa=bodyAxes(a),bb=bodyAxes(b);
 const candidates=[...aa,...bb,...aa.flatMap(x=>bb.map(y=>cross(x,y)))];let best=null;
 if(acceleratorScope?.continuum){const q=continuumBoxSat(acceleratorScope.mode,d,aa,bb,a.shape.halfM,b.shape.halfM,candidates.filter(x=>norm(x)>=1e-10).map(unit),false);if(q){acceleratorScope.satCalls++;if(!q.hit)return null;best={normal:q.normal,depthM:q.value};return {...best,pointM:mul(add(support(a,best.normal),support(b,mul(best.normal,-1))),.5)};}}
 for(const x of candidates){if(norm(x)<1e-10)continue;let n=unit(x);if(dot(d,n)<0)n=mul(n,-1);const depth=radius(a,n)+radius(b,n)-dot(d,n);if(depth<0)return null;if(!best||depth<best.depthM)best={normal:n,depthM:depth};}
 check(best,'SAT axis');return {...best,pointM:mul(add(support(a,best.normal),support(b,mul(best.normal,-1))),.5)};
}
export function rigidGeometry(a,b){a=normalize(a);b=normalize(b);check(a.id!==b.id,'duplicate');return geometry(a,b);}
export function rigidInertia(body){const b=normalize(body),principal=inertia(b),ax=bodyAxes(b);return {principalKgM2:principal,worldKgM2:axes.map((_,i)=>axes.map((_,j)=>ax.reduce((s,a,k)=>s+principal[k]*a[i]*a[j],0))),angularRadps:omega(b)};}
function effective(a,b,ra,rb,n){const x=cross(ra,n),y=cross(rb,n);return (a.fixed?0:1/a.massKg)+(b.fixed?0:1/b.massKg)+dot(x,inverseI(a,x))+dot(y,inverseI(b,y));}
function compiledMass(a,b,ra,rb,n){const J=packDirectionalJacobian(ra,rb,n),x=[-J[3],-J[4],-J[5]],y=[J[9],J[10],J[11]];numericScope.rows++;return (a.fixed?0:1/a.massKg)+(b.fixed?0:1/b.massKg)+dot(x,inverseI(a,x))+dot(y,inverseI(b,y));}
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
 return freeStepNormalized(normalize(body),durationS,gravityMps2);}
function freeStepNormalized(b,durationS,gravityMps2,skipUnusedDrift=false){check(num(durationS,1e-8,1)&&vec(gravityMps2,3,-100,100),'step');
 if(b.fixed)return {body:b,rotationalEnergyDriftJ:0};
 const w=omega(b),angle=norm(w)*durationS;check(angle<=.05,'angular step guard');
 const q=angle===0?[1,0,0,0]:[Math.cos(angle/2),...mul(unit(w),Math.sin(angle/2))];
 const next={...b,orientation:unit(qmul(q,b.orientation)),positionM:add(b.positionM,add(mul(b.velocityMps,durationS),mul(gravityMps2,.5*durationS**2))),velocityMps:add(b.velocityMps,mul(gravityMps2,durationS))};
 if(next[convexData])validateConvexBody(next);else normalize(next);return {body:next,rotationalEnergyDriftJ:skipUnusedDrift?0:.5*(dot(b.angularMomentum,omega(next))-dot(b.angularMomentum,w))};
}
// Same validated free-flight map as the native reference, with batched
// translation/quaternion multiplication. Normalization and validation stay JS.
function compiledFreeFlight(bs,h,g,mode){
 check(num(h,1e-8,1)&&vec(g,3,-100,100),'step');
 const entries=[];
 for(let i=0;i<bs.length;i++){const b=bs[i];if(b.fixed)continue;const body=b[convexData]?b:normalize(b),w=omega(body),angle=norm(w)*h;check(angle<=.05,'angular step guard');
  const delta=angle===0?[1,0,0,0]:[Math.cos(angle/2),...mul(unit(w),Math.sin(angle/2))];entries.push({i,body,delta});
 }
 const out=advanceNativeFlight(entries,h,g,mode);
 for(let j=0;j<entries.length;j++){const {i,body}=entries[j],x=out[j],next={...body,...x,orientation:unit(x.orientation)};if(next[convexData])validateConvexBody(next);else normalize(next);bs[i]={...next,friction:bs[i].friction,restitution:bs[i].restitution};}
 return bs;
}
export const rigidContactPort=Object.freeze({version:1,geometry:rigidGeometry,inertia:rigidInertia,impact:rigidImpact,freeStep:rigidFreeStep});

// Multi-point face contact for oriented cuboids. Clip incident face against reference side planes.
// Edge/edge contact uses closest points of finite supporting segments.
// Sphere pairs retain the existing single point.
function closestEdges(a0,a1,b0,b1){
 const u=sub(a1,a0),v=sub(b1,b0),w=sub(a0,b0),aa=dot(u,u),bb=dot(u,v),cc=dot(v,v),dd=dot(u,w),ee=dot(v,w),det=aa*cc-bb*bb;
 const clamp=x=>Math.max(0,Math.min(1,x));
 const pairs=[[0,clamp(ee/cc)],[1,clamp((ee+bb)/cc)],[clamp(-dd/aa),0],[clamp((bb-dd)/aa),1]];
 if(det>1e-14*aa*cc){const s=(bb*ee-cc*dd)/det,t=(aa*ee-bb*dd)/det;if(s>=0&&s<=1&&t>=0&&t<=1)pairs.push([s,t]);}
 let best;for(const [s,t] of pairs){const p=add(a0,mul(u,s)),q=add(b0,mul(v,t)),d=dot(sub(p,q),sub(p,q));if(!best||d<best.distanceSquaredM2)best={pointA:p,pointB:q,distanceSquaredM2:d};}
 return best;
}
export function rigidClosestEdges(a0,a1,b0,b1){check([a0,a1,b0,b1].every(x=>vec(x))&&norm(sub(a0,a1))>1e-8&&norm(sub(b0,b1))>1e-8,'edge segments');return closestEdges(a0,a1,b0,b1);}
function supportingEdge(b,ax,k,n){let p=b.positionM.slice();for(let i=0;i<3;i++)if(i!==k)p=add(p,mul(ax[i],(dot(n,ax[i])>=0?1:-1)*b.shape.halfM[i]));const d=mul(ax[k],b.shape.halfM[k]);return [sub(p,d),add(p,d)];}
function edgeContact(a,b,aa,bb,c){
 let best=null;for(let i=0;i<3;i++)for(let j=0;j<3;j++){const v=cross(aa[i],bb[j]),l=norm(v);if(l<1e-10)continue;const alignment=Math.abs(dot(mul(v,1/l),c.normal));if(!best||alignment>best.alignment)best={i,j,alignment};}
 check(best&&best.alignment>=1-1e-8,'edge SAT axis');
 const x=closestEdges(...supportingEdge(a,aa,best.i,c.normal),...supportingEdge(b,bb,best.j,mul(c.normal,-1)));
 return {...c,pointM:mul(add(x.pointA,x.pointB),.5),feature:'edge-edge'};
}
function clipPolygon(poly,n,d){
 const out=[];for(let i=0;i<poly.length;i++){const a=poly[i],b=poly[(i+1)%poly.length],da=dot(a,n)-d,db=dot(b,n)-d;
 if(da<=0)out.push(a);if((da<0&&db>0)||(da>0&&db<0))out.push(add(a,mul(sub(b,a),da/(da-db))));}return out;
}
function manifold(a,b,precomputed=null){
 const c=geometry(a,b,precomputed);if(!c)return [];
 if(a.shape.kind!=='box'||b.shape.kind!=='box')return [c];
 const aa=bodyAxes(a),bb=bodyAxes(b);
 const alignment=ax=>Math.max(...ax.map(x=>Math.abs(dot(x,c.normal))));
 const al=alignment(aa),bl=alignment(bb);if(Math.max(al,bl)<1-1e-8)return [edgeContact(a,b,aa,bb,c)];
 const flipped=bl>al+1e-10,ref=flipped?b:a,inc=flipped?a:b,ra=flipped?bb:aa,ia=flipped?aa:bb,n=flipped?mul(c.normal,-1):c.normal;
 const k=ra.map(x=>Math.abs(dot(x,n))).indexOf(Math.max(...ra.map(x=>Math.abs(dot(x,n)))));
 const l=ia.map(x=>Math.abs(dot(x,n))).indexOf(Math.max(...ia.map(x=>Math.abs(dot(x,n)))));
 const face=add(ref.positionM,mul(ra[k],Math.sign(dot(ra[k],n))*ref.shape.halfM[k]));
 const centre=add(inc.positionM,mul(ia[l],-Math.sign(dot(ia[l],n))*inc.shape.halfM[l]));
 const u=(l+1)%3,v=(l+2)%3;
 let poly=[[-1,-1],[1,-1],[1,1],[-1,1]].map(([x,y])=>add(centre,add(mul(ia[u],x*inc.shape.halfM[u]),mul(ia[v],y*inc.shape.halfM[v]))));
 if(acceleratorScope?.continuum){const planes=[];for(let j=0;j<3;j++)if(j!==k)for(const sign of [-1,1]){const m=mul(ra[j],sign);planes.push([...m,dot(ref.positionM,m)+ref.shape.halfM[j]]);}
  const q=continuumClipFace(acceleratorScope.mode,poly,planes,face,n);if(q){acceleratorScope.clipCalls++;const out=[];for(const p of q)if(!out.some(x=>norm(sub(x.pointM,p.pointM))<1e-9))out.push({normal:c.normal,...p});return out.length?out:[c];}}
 for(let j=0;j<3;j++)if(j!==k)for(const sign of [-1,1]){const m=mul(ra[j],sign);poly=clipPolygon(poly,m,dot(ref.positionM,m)+ref.shape.halfM[j]);}
 const out=[];for(const p of poly){const depth=-dot(sub(p,face),n);if(depth>=-1e-10){const pointM=add(p,mul(n,Math.max(0,depth)*.5));if(!out.some(x=>norm(sub(x.pointM,pointM))<1e-9))out.push({normal:c.normal,depthM:Math.max(0,depth),pointM});}}
 return out.length?out:[c];
}
export function rigidManifold(a,b){a=normalize(a);b=normalize(b);check(a.id!==b.id,'duplicate');return manifold(a,b);}
function aabb(b){const h=axes.map(n=>radius(b,n));return {lo:sub(b.positionM,h),hi:add(b.positionM,h)};}
function worldPairs(bs,charge){const order=bs.map((b,i)=>({i,...aabb(b)})).sort((a,b)=>a.lo[0]-b.lo[0]||a.i-b.i);const fast=acceleratorScope&&scanNativeAabbs(order,bs,acceleratorScope.mode);if(fast){charge(fast.work);acceleratorScope.compiledScans++;return fast.pairs;}const out=[];
 for(let i=0;i<order.length;i++)for(let j=i+1;j<order.length;j++){charge(1);const a=order[i],b=order[j];if(b.lo[0]>a.hi[0])break;if(bs[a.i].fixed&&bs[b.i].fixed)continue;if([1,2].every(k=>a.lo[k]<=b.hi[k]&&b.lo[k]<=a.hi[k])){check(out.length<100000,'pair cap');out.push([Math.min(a.i,b.i),Math.max(a.i,b.i)]);}}
 return out.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);}
function validateConvexBody(b){normalize({...b,shape:{kind:'sphere',radiusM:1}});}
function convexWorldBody(b){if(b.shape?.kind!=='convex')return worldBody(b);const x=worldBody({...b,shape:{kind:'sphere',radiusM:1}});const data=prepareConvex(b);return {...x,shape:{kind:'convex',vertices:b.shape.vertices.map(v=>v.slice()),triangles:b.shape.triangles.map(f=>f.slice())},[convexData]:data};}
function bodySize(b){return b[convexData]?.size??(b.shape.kind==='sphere'?b.shape.radiusM:Math.min(...b.shape.halfM));}
function bodyExtent(b){return b[convexData]?.extent??(b.shape.kind==='sphere'?b.shape.radiusM:norm(b.shape.halfM));}
function isConvexPair(a,b){return !!(a[convexData]||b[convexData]);}
function worldBody(b){const x=normalize(b);check(num(b.friction,0,2)&&num(b.restitution,0,1),'coefficients');return {...x,friction:b.friction,restitution:b.restitution};}
export function createRigidWorld(config){return makeWorld(config,false);}
function makeWorld(config,convex){check(config&&Array.isArray(config.bodies)&&config.bodies.length<=2048&&vec(config.gravityMps2,3,-100,100),'world');const bodies=Array.from(config.bodies,convex?convexWorldBody:worldBody);check(new Set(bodies.map(b=>b.id)).size===bodies.length,'duplicate');return {version:1,timeS:0,gravityMps2:config.gravityMps2.slice(),bodies,...(['multitudo-v1','scala-v1'].includes(config.populationProfile)?{populationProfile:config.populationProfile}:{})};}
function totalEnergy(bs,g){return bs.reduce((s,b)=>s+energy(b)-(b.fixed?0:b.massKg*dot(g,b.positionM)),0);}
// Signed separation lower bound: exact for spheres outside boxes; separating
// projection gap for cuboids. A positive gap bounds Euclidean separation below.
function separationBound(a,b){
 const d=sub(b.positionM,a.positionM);
 if(a.shape.kind==='sphere'&&b.shape.kind==='sphere')return norm(d)-a.shape.radiusM-b.shape.radiusM;
 if(a.shape.kind==='box'&&b.shape.kind==='sphere')return separationBound(b,a);
 if(a.shape.kind==='sphere'){
  const ax=bodyAxes(b);
  const q=ax.map((v,i)=>Math.max(0,Math.abs(dot(d,v))-b.shape.halfM[i]));
  return norm(q)-a.shape.radiusM;
 }
 const aa=bodyAxes(a),bb=bodyAxes(b);let gap=-Infinity;
 if(acceleratorScope?.continuum){const q=continuumBoxSat(acceleratorScope.mode,d,aa,bb,a.shape.halfM,b.shape.halfM,[...aa,...bb,...aa.flatMap(v=>bb.map(w=>cross(v,w)))].filter(x=>norm(x)>=1e-10).map(unit),true);if(q){acceleratorScope.satCalls++;return q.value;}}
 for(const x of [...aa,...bb,...aa.flatMap(v=>bb.map(w=>cross(v,w)))]){
  const l=norm(x);if(l<1e-10)continue;const n=mul(x,1/l);gap=Math.max(gap,Math.abs(dot(d,n))-radius(a,n)-radius(b,n));
 }return gap;
}
// Conservative swept AABB broad phase for the v5 solver. Bounds cover the entire
// nominal flight, including rotational support motion and componentwise acceleration.
function sweptCandidates(bs,motion,h,skin,charge){
 const items=bs.map((b,i)=>{charge(6);const a=aabb(b),m=motion[i],pad=m.rot*h+skin;
  const lo=a.lo.map((x,k)=>x+Math.min(0,b.velocityMps[k]*h)-.5*Math.abs(m.acc[k])*h*h-pad);
  const hi=a.hi.map((x,k)=>x+Math.max(0,b.velocityMps[k]*h)+.5*Math.abs(m.acc[k])*h*h+pad);
  return {i,lo,hi};}).sort((a,b)=>a.lo[0]-b.lo[0]||a.i-b.i);
 const fast=acceleratorScope&&scanNativeAabbs(items,bs,acceleratorScope.mode);if(fast){charge(fast.work);acceleratorScope.compiledScans++;return fast.pairs;}
 const out=[];for(let i=0;i<items.length;i++)for(let j=i+1;j<items.length;j++){charge(1);const a=items[i],b=items[j];if(b.lo[0]>a.hi[0])break;if(bs[a.i].fixed&&bs[b.i].fixed)continue;if([1,2].every(k=>a.lo[k]<=b.hi[k]&&b.lo[k]<=a.hi[k]))out.push([Math.min(a.i,b.i),Math.max(a.i,b.i)]);}
 return out.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
}
function sweptStep(bs,g,limit,skin,query,charge,broadphase=false){
 let h=limit,linearQueries=0,boundedPairs=0,impactCandidates=0;
 const size=bodySize;
 const motion=bs.map(b=>{
  const w=norm(omega(b)),turn=b.fixed?0:w,rot=b.shape.kind!=='sphere'?turn*bodyExtent(b):0;
  if(turn>0)h=Math.min(h,.049/turn);
  return {rot,turn,acc:b.fixed?zero():g};
 });
 const pairs=broadphase?sweptCandidates(bs,motion,h,skin,charge):bs.flatMap((_,i)=>bs.slice(i+1).map((_,k)=>[i,i+k+1]));
 for(const [i,j] of pairs){
  const a=bs[i],b=bs[j];if(a.fixed&&b.fixed)continue;charge(16);
  const x=motion[i],y=motion[j],v=norm(sub(b.velocityMps,a.velocityMps)),acc=norm(sub(y.acc,x.acc)),speed=v+x.rot+y.rot;
  const localSkin=Math.min(skin,.02*Math.min(size(a),size(b)));
  const convex=isConvexPair(a,b);
  if(convex){const gapSphere=norm(sub(a.positionM,b.positionM))-bodyExtent(a)-bodyExtent(b);if(gapSphere>localSkin+speed*h+.5*acc*h*h){boundedPairs++;continue;}}
  const gap=convex?convexPair(a,b,charge,false).gap:separationBound(a,b);
  // A fixed separating axis remains valid over the interval as long as
  // relative translation + rotational support motion does not close its gap.
  // For near/overlapping pairs limit incremental motion to the local skin.
  if(!isConvexPair(a,b)&&gap>localSkin&&acc===0&&x.rot===0&&y.rot===0){
   charge(16);linearQueries++;
   const hit=query(a,b,h);
   if(hit.status==='clear')continue;
   if(hit.status==='impact'&&hit.timeS>0&&v>0){
    impactCandidates++;h=Math.min(h,hit.timeS+localSkin/(4*v));continue;
   }
  }
  boundedPairs++;
  const allowed=Math.max(0,gap-localSkin*.1)+localSkin*.25;
  if(speed>0||acc>0){const denominator=speed+Math.sqrt(speed*speed+2*acc*allowed);h=Math.min(h,2*allowed/denominator);}
 }
 return {h,linearQueries,boundedPairs,impactCandidates,sweepPairs:pairs.length};
}
// A reduced bilateral point grip: shared world impulse, finite preload and torque budget.
function gripRows(bs,grips,h,stats,charge,indices){
 const ids=indices??new Map(bs.map((b,i)=>[b.id,i])),rows=[];
 for(const g of grips){charge(8);if(g.status!=='active')continue;const i=ids.get(g.a),j=ids.get(g.b),a=bs[i],b=bs[j];
  const pa=add(a.positionM,rotate(a.orientation,g.anchorALocalM)),pb=add(b.positionM,rotate(b.orientation,g.anchorBLocalM)),gap=norm(sub(pa,pb)),st=stats.get(g.id);
  st.peakGapM=Math.max(st.peakGapM,gap);if(gap>g.releaseDistanceM){g.status='lost';g.reason='anchor-separation';continue;}
  const p=mul(add(pa,pb),.5),ra=sub(p,a.positionM),rb=sub(p,b.positionM),arm=Math.max(norm(ra),norm(rb));
  const limit=h*Math.min(g.maxForceN,g.friction*g.preloadN,arm>0?g.maxTorqueNm/arm:Infinity);
  rows.push({g,i,j,ra,rb,limit,lambda:zero(),saturated:false});
 }return rows;
}
function solveGrip(bs,c,st,charge){charge(1);const a=bs[c.i],b=bs[c.j],v=relative(a,b,c.ra,c.rb),speed=norm(v);if(speed<=1e-14)return;
 const n=mul(v,1/speed),k=effective(a,b,c.ra,c.rb,n);let next=sub(c.lambda,mul(n,speed/k));const l=norm(next);if(l>c.limit){next=mul(next,c.limit/l);c.saturated=true;}
 const dj=sub(next,c.lambda),before=energy(a)+energy(b);c.lambda=next;bs[c.i]=apply(a,c.ra,mul(dj,-1));bs[c.j]=apply(b,c.rb,dj);st.impulseEnergyChangeJ+=energy(bs[c.i])+energy(bs[c.j])-before;
}
function finishGrips(bs,rows,stats,h){for(const c of rows){const a=bs[c.i],b=bs[c.j],st=stats.get(c.g.id);st.solvedSteps++;st.impulseOnBNs=add(st.impulseOnBNs,c.lambda);st.impulseOnANs=sub(st.impulseOnANs,c.lambda);st.angularImpulseOnAKgM2ps=add(st.angularImpulseOnAKgM2ps,cross(c.ra,mul(c.lambda,-1)));st.angularImpulseOnBKgM2ps=add(st.angularImpulseOnBKgM2ps,cross(c.rb,c.lambda));st.peakForceN=Math.max(st.peakForceN,norm(c.lambda)/h);st.peakTorqueNm=Math.max(st.peakTorqueNm,norm(cross(c.ra,c.lambda))/h,norm(cross(c.rb,c.lambda))/h);st.lastRelativeSpeedMps=norm(relative(a,b,c.ra,c.rb));if(c.saturated)st.saturatedSteps++;}}
// Angular velocity constraint for a contact-admitted pivot. No pose projection.
function angularRows(bs,grips,h,indices){
 const ids=indices??new Map(bs.map((b,i)=>[b.id,i])),rows=[];
 for(const g of grips??[]){if(g.status!=='active'||!g.axisALocal)continue;const i=ids.get(g.a),j=ids.get(g.b),a=bs[i],b=bs[j],n=rotate(a.orientation,g.axisALocal),m=rotate(b.orientation,g.axisBLocal);
  if(dot(n,m)<Math.cos(g.maxAxisErrorRad)){g.status='lost';g.reason='axis-drift';continue;}
  rows.push({g,i,j,n,limit:h*g.angularTorqueNm,lambda:zero()});
 }return rows;
}
function solveAngular(bs,c,charge){
 charge(1);const a=bs[c.i],b=bs[c.j],w=sub(omega(b),omega(a)),v=sub(w,mul(c.n,dot(w,c.n))),speed=norm(v);if(speed<1e-14)return;
 const u=mul(v,1/speed),k=dot(u,add(inverseI(a,u),inverseI(b,u)));if(k<=0)return;
 let next=sub(c.lambda,mul(u,speed/k));const l=norm(next);if(l>c.limit)next=mul(next,c.limit/l);
 const dj=sub(next,c.lambda);c.lambda=next;
 if(!a.fixed)bs[c.i]={...a,angularMomentum:sub(a.angularMomentum,dj)};
 if(!b.fixed)bs[c.j]={...b,angularMomentum:add(b.angularMomentum,dj)};
}
// Native joint frame geometry, SI, COM-local anchors. No pose mutation.
export function articulatedJointFrame(a,b,j){
 const pa=add(a.positionM,rotate(a.orientation,j.anchorALocalM)),pb=add(b.positionM,rotate(b.orientation,j.anchorBLocalM)),d=sub(pb,pa),p=mul(add(pa,pb),.5);
 const n=j.axisALocal?rotate(a.orientation,j.axisALocal):null,m=j.axisBLocal?rotate(b.orientation,j.axisBLocal):null;
 const u=j.refALocal?rotate(a.orientation,j.refALocal):null,v=j.refBLocal?rotate(b.orientation,j.refBLocal):null;
 const axisErrorRad=n?Math.acos(Math.max(-1,Math.min(1,dot(n,m)))):null;
 let angleRad=null;if(n&&u&&v){const w=sub(v,mul(n,dot(v,n)));if(norm(w)>1e-10)angleRad=Math.atan2(dot(n,cross(u,unit(w))),dot(u,unit(w)));}
 const displacementM=n?dot(d,n):null,transverseGapM=n?norm(sub(d,mul(n,displacementM))):norm(d);
 return {pointM:p,anchorAWorldM:pa,anchorBWorldM:pb,axisWorld:n,axisErrorRad,angleRad,displacementM,transverseGapM,anchorGapM:norm(d)};
}
// Configuration error is converted into a bounded relative velocity target.
// All correction impulses remain inside the existing joint caps and row solve.
function equilibriumBias(a,b,j,f,h,config){
 const rate=config.relaxationS===undefined?config.gain/h:1/config.relaxationS;
 const cap=(v,c)=>norm(v)>c?mul(v,c/norm(v)):v;
 let d=sub(f.anchorBWorldM,f.anchorAWorldM),angular=zero();
 const n=f.axisWorld;
 if(j.kind==='slider')d=sub(d,mul(n,dot(d,n)));
 if(n){const m=rotate(b.orientation,j.axisBLocal),axis=cross(n,m),l=norm(axis);
  angular=l>1e-14?mul(axis,config.relaxationS===undefined?-config.gain*f.axisErrorRad/(h*l):-rate*f.axisErrorRad/l):zero();
  if(j.kind==='slider')angular=add(angular,mul(n,config.relaxationS===undefined?-config.gain*f.angleRad/h:-rate*f.angleRad));
 }
 return {linear:cap(mul(d,-rate),config.maxLinearMps),angular:cap(angular,config.maxAngularRadps),positiveJ:0,signedJ:0};
}
function jointRows(bs,joints,h,stats,charge,indices,equilibrium=null){
 const ids=indices??new Map(bs.map((b,i)=>[b.id,i])),rows=[];
 for(const j of joints??[]){charge(12);const i=ids.get(j.a),k=ids.get(j.b),a=bs[i],b=bs[k],f=articulatedJointFrame(a,b,j),n=f.axisWorld,ra=sub(f.pointM,a.positionM),rb=sub(f.pointM,b.positionM);
  if(!(j.kind==='slider'?f.transverseGapM<=j.maxGapM:f.anchorGapM<=j.maxGapM))check(false,'joint anchor drift: '+j.id+' gap='+ (j.kind==='slider'?f.transverseGapM:f.anchorGapM)+' cap='+j.maxGapM);
  if(n&&!(f.axisErrorRad<=j.maxAxisErrorRad&&f.angleRad!==null))check(false,'joint axis drift: '+j.id+' axis='+f.axisErrorRad+' cap='+j.maxAxisErrorRad);
  if(j.kind==='slider'&&Math.abs(f.angleRad)>j.maxAxisErrorRad)check(false,'slider twist drift: '+j.id+' twist='+f.angleRad+' cap='+j.maxAxisErrorRad);
  const q=j.kind==='hinge'?f.angleRad:j.kind==='slider'?f.displacementM:null;
  if(q!==null&&!(q>=j.min-j.limitTolerance&&q<=j.max+j.limitTolerance))check(false,'joint limit drift: '+j.id+' coordinate='+q+' interval=['+j.min+','+j.max+'] tolerance='+j.limitTolerance);
  const st=stats.get(j.id);st.peakGapM=Math.max(st.peakGapM,j.kind==='slider'?f.transverseGapM:f.anchorGapM);st.peakAxisErrorRad=Math.max(st.peakAxisErrorRad,f.axisErrorRad??0);
  // Half of the torque allowance covers point-force moments, half direct couples.
  const arm=Math.max(norm(ra),norm(rb)),pointTorque=j.kind==='ball'?j.maxTorqueNm:j.maxTorqueNm*.5;
  rows.push({j,i,k,n,ra,rb,q,h,...(equilibrium?{bias:equilibriumBias(a,b,j,f,h,equilibrium)}:{}),lin:zero(),ang:zero(),stop:0,linCap:h*Math.min(j.maxForceN,arm>0?pointTorque/arm:Infinity),angCap:h*j.maxTorqueNm*.5,...(numericScope&&n?{axisMass:j.kind==='hinge'?dot(n,add(inverseI(a,n),inverseI(b,n))):compiledMass(a,b,ra,rb,n)}:{})});
 }return rows;
}
function jointApplyAngular(bs,c,dj){const a=bs[c.i],b=bs[c.k];if(!a.fixed)bs[c.i]={...a,angularMomentum:sub(a.angularMomentum,dj)};if(!b.fixed)bs[c.k]={...b,angularMomentum:add(b.angularMomentum,dj)};}
function jointApplyLinear(bs,c,dj){bs[c.i]=apply(bs[c.i],c.ra,mul(dj,-1));bs[c.k]=apply(bs[c.k],c.rb,dj);}
function solveJoint(bs,c,charge){
 const before=c.bias?energy(bs[c.i])+energy(bs[c.k]):0;solveJointCore(bs,c,charge);
 if(c.bias){const d=energy(bs[c.i])+energy(bs[c.k])-before;c.bias.signedJ+=d;c.bias.positiveJ+=Math.max(0,d);charge(4);}
}
function solveJointCore(bs,c,charge){
 charge(4);let a=bs[c.i],b=bs[c.k],v=relative(a,b,c.ra,c.rb);
 if(c.j.kind==='slider')v=sub(v,mul(c.n,dot(v,c.n)));
 if(c.bias)v=sub(v,c.bias.linear);
 const speed=norm(v);if(speed>1e-14){const u=mul(v,1/speed);let next=sub(c.lin,mul(u,speed/effective(a,b,c.ra,c.rb,u)));const l=norm(next),cap=Math.max(0,c.linCap-(c.j.kind==='slider'?Math.abs(c.stop):0));if(l>cap)next=mul(next,cap/l);jointApplyLinear(bs,c,sub(next,c.lin));c.lin=next;}
 if(c.j.kind==='ball')return;
 a=bs[c.i];b=bs[c.k];let w=sub(omega(b),omega(a));
 if(c.j.kind==='hinge')w=sub(w,mul(c.n,dot(w,c.n)));
 if(c.bias)w=sub(w,c.bias.angular);
 const spin=norm(w);if(spin>1e-14){const u=mul(w,1/spin),k=dot(u,add(inverseI(a,u),inverseI(b,u)));if(k>0){let next=sub(c.ang,mul(u,spin/k));const cap=Math.max(0,c.angCap-(c.j.kind==='hinge'?Math.abs(c.stop):0)),l=norm(next);if(l>cap)next=mul(next,cap/l);jointApplyAngular(bs,c,sub(next,c.ang));c.ang=next;}}
 a=bs[c.i];b=bs[c.k];const hinge=c.j.kind==='hinge',n=c.n,rate=hinge?dot(sub(omega(b),omega(a)),n):dot(relative(a,b,c.ra,c.rb),n);
 // Passive predictive limits only: never drive a body back into range by injecting energy.
 const lo=Math.min(0,(c.j.min-c.q)/c.h),hi=Math.max(0,(c.j.max-c.q)/c.h),target=Math.max(lo,Math.min(hi,rate));
 const k=c.axisMass??(hinge?dot(n,add(inverseI(a,n),inverseI(b,n))):effective(a,b,c.ra,c.rb,n));
 if(k>0){const cap=Math.max(0,hinge?c.angCap-norm(c.ang):c.linCap-norm(c.lin)),next=Math.max(-cap,Math.min(cap,c.stop+(target-rate)/k));const dj=mul(n,next-c.stop);if(hinge)jointApplyAngular(bs,c,dj);else jointApplyLinear(bs,c,dj);c.stop=next;}
}
function finishJoints(bs,rows,stats,h){for(const c of rows){const st=stats.get(c.j.id),lin=add(c.lin,c.j.kind==='slider'?mul(c.n,c.stop):zero()),ang=add(c.ang,c.j.kind==='hinge'?mul(c.n,c.stop):zero());st.steps++;st.impulseOnBNs=add(st.impulseOnBNs,lin);st.impulseOnANs=sub(st.impulseOnANs,lin);st.angularImpulseOnBKgM2ps=add(st.angularImpulseOnBKgM2ps,add(cross(c.rb,lin),ang));st.angularImpulseOnAKgM2ps=add(st.angularImpulseOnAKgM2ps,sub(cross(c.ra,mul(lin,-1)),ang));st.peakForceN=Math.max(st.peakForceN,norm(lin)/h);st.peakTorqueNm=Math.max(st.peakTorqueNm,norm(add(cross(c.rb,lin),ang))/h,norm(sub(cross(c.ra,mul(lin,-1)),ang))/h);st.limitImpulseAbs+=Math.abs(c.stop);}}

// Components of the current native constraint graph. Fixed bodies have no
// mutable mechanical velocity and therefore do not join independent islands.
// Joint warm-start guesses, only within a single public step. Stop impulses
// are intentionally excluded. Current geometric limits and caps remain authoritative.
function warmJointRows(bs,rows,cache,report,charge){
 for(const c of rows){const old=cache.get(c.j.id);if(!old)continue;charge(8);
  const a=bs[c.i],b=bs[c.k],ratio=c.h/old.h;
  if(ratio<.5||ratio>2||norm(sub(c.ra,old.ra))>.001||norm(sub(c.rb,old.rb))>.001||(c.n&&dot(c.n,old.n)<.999))continue;
  let lin=mul(old.lin,ratio),ang=mul(old.ang,ratio);
  if(c.j.kind==='slider')lin=sub(lin,mul(c.n,dot(c.n,lin)));
  if(c.j.kind==='hinge')ang=sub(ang,mul(c.n,dot(c.n,ang)));
  const clamp=(v,cap)=>norm(v)>cap?mul(v,cap/norm(v)):v;lin=clamp(lin,c.linCap);ang=clamp(ang,c.angCap);
  if(norm(lin)+norm(ang)===0)continue;
  const before=energy(a)+energy(b);jointApplyLinear(bs,c,lin);jointApplyAngular(bs,c,ang);
  const delta=energy(bs[c.i])+energy(bs[c.k])-before;
  if(!Number.isFinite(delta)||delta>0){bs[c.i]=a;bs[c.k]=b;report.rejected++;continue;}
  c.lin=lin;c.ang=ang;report.accepted++;report.energyChangeJ+=delta;
 }
}
function storeJointRows(rows,cache){cache.clear();for(const c of rows)cache.set(c.j.id,{h:c.h,n:c.n,ra:c.ra,rb:c.rb,lin:c.lin,ang:c.ang});}
// Measure current constraint violations, not just small changes between sweeps.
// Saturated constraints may retain nonzero residual and therefore use full budget.
function constraintResidual(bs,g,charge){
 const r={linearMps:0,angularRadps:0,frictionImpulseNs:0};
 for(const c of g.rows[0]){charge(4);const a=bs[c.i],b=bs[c.j],v=relative(a,b,c.ra,c.rb),vn=dot(v,c.normal),gap=vn-c.target;
  r.linearMps=Math.max(r.linearMps,c.jn>1e-12?Math.abs(gap):Math.max(0,-gap));
  const t=sub(v,mul(c.normal,vn)),speed=norm(t),cap=c.mu*c.jn;let jt=c.jt;
  if(speed>1e-14){const u=unit(t);jt=sub(jt,mul(u,speed/effective(a,b,c.ra,c.rb,u)));}
  if(norm(jt)>cap)jt=mul(jt,cap/norm(jt));r.frictionImpulseNs=Math.max(r.frictionImpulseNs,norm(sub(jt,c.jt)));
 }
 for(const c of g.rows[3]){charge(4);const a=bs[c.i],b=bs[c.k],v=relative(a,b,c.ra,c.rb),w=sub(omega(b),omega(a)),slider=c.j.kind==='slider',hinge=c.j.kind==='hinge';
  r.linearMps=Math.max(r.linearMps,norm(slider?sub(v,mul(c.n,dot(v,c.n))):v));
  if(c.j.kind!=='ball'){
   r.angularRadps=Math.max(r.angularRadps,norm(hinge?sub(w,mul(c.n,dot(w,c.n))):w));
   const rate=dot(hinge?w:v,c.n),lo=Math.min(0,(c.j.min-c.q)/c.h),hi=Math.max(0,(c.j.max-c.q)/c.h),err=Math.max(0,lo-rate,rate-hi);
   if(hinge)r.angularRadps=Math.max(r.angularRadps,err);else r.linearMps=Math.max(r.linearMps,err);
  }
 }
 return r;
}

function constraintIslands(bs,cs,gs,ars,js,charge){
 const parent=bs.map((_,i)=>i),root=i=>{while(parent[i]!==i){parent[i]=parent[parent[i]];i=parent[i];}return i;};
 const endpoints=(c,k)=>[c.i,k===3?c.k:c.j];
 const all=[cs,gs,ars,js];
 for(let k=0;k<all.length;k++)for(const c of all[k]){charge(1);const [i,j]=endpoints(c,k);if(!bs[i].fixed&&!bs[j].fixed){const a=root(i),b=root(j);if(a!==b)parent[b]=a;}}
 const map=new Map();
 for(let k=0;k<all.length;k++)for(const c of all[k]){charge(1);const [i,j]=endpoints(c,k),key=root(bs[i].fixed?j:i);
  if(!map.has(key))map.set(key,{rows:[[],[],[],[]],bodies:new Set(),asleep:false});
  const g=map.get(key);g.rows[k].push(c);if(!bs[i].fixed)g.bodies.add(i);if(!bs[j].fixed)g.bodies.add(j);
 }
 return [...map.values()].map(g=>({...g,bodies:[...g.bodies].sort((a,b)=>a-b)}));
}
// Compare the complete mutable iteration state of a grip-free island. Exact
// repeat means subsequent identical iterations are a discrete fixed point.
// Grip energy telemetry is incremental, so grip islands are never skipped.
function islandSnapshot(bs,g,buffer=null){
 const out=buffer??[];let k=0;const put=v=>{out[k++]=v;};for(const i of g.bodies){for(const x of bs[i].velocityMps)put(x);for(const x of bs[i].angularMomentum)put(x);}
 for(const c of g.rows[0]){put(c.jn);for(const x of c.jt)put(x);}
 for(const c of g.rows[3]){for(const x of c.lin)put(x);for(const x of c.ang)put(x);put(c.stop);}
 return out;
}

function stepRigidWorldCore(state,options,persistent=null,sweep=null){
 if(!sweep?.compiled&&(!sweep?.kernel||sweep.kernel==='reference'))return stepRigidWorldKernel(state,options,persistent,sweep);
 const previous=inertiaScope,priorNumeric=numericScope,priorAccel=acceleratorScope,scope={frames:new WeakMap(),hits:0,misses:0};
 const mode=sweep.kernel??'reference',numeric=mode==='reference'?null:{rows:0,wasm:mode==='wasm'?wasmDot3Kernel():null};inertiaScope=scope;numericScope=numeric;acceleratorScope=sweep.accelerator?{mode,continuum:sweep.continuum,geometryBatch:sweep.geometryBatch,batchCalls:0,batchPairs:0,context:sweep.continuumContext?continuumContexts.get(sweep.continuumContext):null,persistentAxisHits:0,persistentInertiaHits:0,axisInvalidations:0,inertiaInvalidations:0,satCalls:0,clipCalls:0,projectionCalls:0,compiledScans:0,compiledFlights:0,axes:new WeakMap(),axisHits:0,axisMisses:0,workspace:{allocations:0,samples:0,directBytes:0}}:null;
 try{const o=stepRigidWorldKernel(state,options,persistent,sweep);o.report.compilation={primitiveFrameHits:scope.hits,primitiveFrameMisses:scope.misses,...(numeric?{kernel:mode,compiledDirectionalRows:numeric.rows}:{})};if(acceleratorScope){const a=acceleratorScope,w=a.workspace;o.report.accelerator={axisHits:a.axisHits,axisMisses:a.axisMisses,compiledScans:a.compiledScans,compiledFlights:a.compiledFlights,...(a.continuum?{continuum:{satCalls:a.satCalls,clipCalls:a.clipCalls,projectionCalls:a.projectionCalls,batchCalls:a.batchCalls,batchPairs:a.batchPairs,persistentAxisHits:a.persistentAxisHits,persistentInertiaHits:a.persistentInertiaHits,axisInvalidations:a.axisInvalidations,inertiaInvalidations:a.inertiaInvalidations}}:{}),workspaceAllocations:w.allocations,packedSamples:w.samples,directBytes:w.directBytes};}return o;}finally{inertiaScope=previous;numericScope=priorNumeric;acceleratorScope=priorAccel;}
}
function stepRigidWorldKernel(state,{durationS,substeps=1,iterations=24,maxDepthFraction=.1,slopM=1e-6}={},persistent=null,sweep=null){
 check(state?.version===1&&num(state.timeS,0,1e9),'state');const s=makeWorld(state,!!sweep?.convex);const indices=sweep?.bodyIndices;if(indices)check(indices instanceof Map&&indices.size===s.bodies.length&&s.bodies.every((b,i)=>indices.get(b.id)===i),'compiled body indices');
 check(num(durationS,1e-6,1)&&Number.isInteger(substeps)&&substeps>=1&&substeps<=512&&Number.isInteger(iterations)&&iterations>=1&&iterations<=64&&num(maxDepthFraction,.001,.2)&&num(slopM,0,.001),'options');
 const nominalH=durationS/substeps;let h=nominalH;check(h>=1e-8&&state.timeS+durationS>state.timeS&&state.timeS+durationS<=1e9,'clock');
 let work=0,points=0,peakDepthM=0,freeDriftJ=0,impulseChangeJ=0,projectionChangeJ=0,maxClosingMps=0,maxNormalResidualMps=0,maxFrictionExcessNs=0,maxStickResidualMps=0,warmMatches=0,warmEnergyChangeJ=0;
 let cache=persistent?.cache??[],oldH=persistent?.lastStepS??0;
 const grips=sweep?.grips?JSON.parse(JSON.stringify(sweep.grips)):null,gripStats=new Map((grips??[]).map(g=>[g.id,{id:g.id,solvedSteps:0,saturatedSteps:0,peakGapM:0,peakForceN:0,peakTorqueNm:0,lastRelativeSpeedMps:0,impulseOnANs:zero(),impulseOnBNs:zero(),angularImpulseOnAKgM2ps:zero(),angularImpulseOnBKgM2ps:zero(),impulseEnergyChangeJ:0}]));
 const fixedContactReactions=new Map(),mobileContactReactions=new Map(),equilibriumStats=new Map();
 const frictionPairs=new Map((sweep?.toolFrictionPairs??[]).map(p=>[JSON.stringify([p.toolBodyId,p.workpieceBodyId].sort()),p])),frictionStats=new Map();
 const tangential=(v,n)=>sub(v,mul(n,dot(v,n)));
 if(sweep?.islandIterationRequests!=null){const requests=sweep.islandIterationRequests,ids=new Set(s.bodies.filter(b=>!b.fixed).map(b=>b.id));check(sweep.islands&&typeof requests==='object'&&!Array.isArray(requests)&&Object.entries(requests).every(([id,n])=>ids.has(id)&&Number.isInteger(n)&&n>=1&&n<=iterations),'island iteration requests');}
 const jointStats=new Map((sweep?.joints??[]).map(j=>[j.id,{id:j.id,steps:0,peakGapM:0,peakAxisErrorRad:0,impulseOnANs:zero(),impulseOnBNs:zero(),angularImpulseOnAKgM2ps:zero(),angularImpulseOnBKgM2ps:zero(),peakForceN:0,peakTorqueNm:0,limitImpulseAbs:0}]));
 const charge=n=>{work+=n;check(work<=20000000,'work cap');};
 const before=totalEnergy(s.bodies,s.gravityMps2),size=bodySize;
 const smallest=Math.min(...s.bodies.map(size));
 let actualSteps=0,linearQueries=0,boundedPairs=0,impactCandidates=0,minStepS=nominalH,sweepPairs=0,sweptTailRepartitions=0;
 const islandStats={islandsBuilt:0,maxMobileBodies:0,passes:0,skippedPasses:0,fixedPointIslands:0};
 const packedStats={substeps:0,rows:0,packedBytes:0,iterations:0,parallelIslands:0,workerBatches:0,gripRows:0,gripFallbackSubsteps:0,workerCopiedBytes:0,workerSharedBytes:0};
 const jointWarmStats={accepted:0,rejected:0,energyChangeJ:0},residualStats={stoppedIslands:0,checks:0,maxAcceptedLinearMps:0,maxAcceptedAngularRadps:0,maxAcceptedFrictionImpulseNs:0};
 const profile=sweep?.profile?{scheduleMs:0,flightMs:0,contactsMs:0,warmStartMs:0,rowsMs:0,iterationsMs:0,telemetryMs:0,projectionMs:0}:null;let stamp=profile?performance.now():0;
 const mark=k=>{if(profile){const t=performance.now();profile[k]+=t-stamp;stamp=t;}};
 for(let k=0,elapsed=0;sweep?elapsed<durationS:k<substeps;k++){
  if(sweep){
   check(k<sweep.maxSteps,'swept step cap');const remaining=durationS-elapsed;
   const q=sweptStep(s.bodies,s.gravityMps2,Math.min(nominalH,remaining),sweep.skinM,sweep.query,charge,!!sweep.broadphase);
   h=q.h;
   // If the conservative upper bound leaves a non-roundoff tail shorter than
   // the admitted minimum, shorten this step, not the guard. The next interval
   // is independently rescheduled from its new physical state.
   const tail=remaining-h,roundoff=1e-14*Math.max(1,durationS),minH=1e-8;
   if(tail>=roundoff&&tail<minH&&h>=minH){const adjusted=remaining-minH*(1+1e-6);if(adjusted>=minH&&adjusted<h){h=adjusted;sweptTailRepartitions++;}}
   if(!(h>=minH&&elapsed+h>elapsed))check(false,'swept resolution cap: h='+h+' remaining='+remaining+' elapsed='+elapsed+' duration='+durationS);
   linearQueries+=q.linearQueries;boundedPairs+=q.boundedPairs;impactCandidates+=q.impactCandidates;sweepPairs+=q.sweepPairs;
   minStepS=Math.min(minStepS,h);elapsed=h===remaining?durationS:elapsed+h;
   // Avoid an unrepresentably small tail from floating-point accumulation.
   if(durationS-elapsed<1e-14*Math.max(1,durationS))elapsed=durationS;
  }
  mark('scheduleMs');actualSteps++;
  charge(s.bodies.length);const start=totalEnergy(s.bodies,s.gravityMps2);
  if(acceleratorScope&&nativeFlightAvailable(acceleratorScope.mode)){s.bodies=compiledFreeFlight(s.bodies,h,s.gravityMps2,acceleratorScope.mode);acceleratorScope.compiledFlights++;}
  else s.bodies=s.bodies.map(b=>{if(b.fixed)return b;const extent=bodyExtent(b);if(!sweep)check((norm(b.velocityMps)+norm(s.gravityMps2)*h+norm(omega(b))*extent)*h<=.1*smallest,'travel guard');const r=acceleratorScope?freeStepNormalized(b[convexData]?b:normalize(b),h,s.gravityMps2,true):b[convexData]?freeStepNormalized(b,h,s.gravityMps2):rigidFreeStep(b,h,s.gravityMps2);return {...r.body,friction:b.friction,restitution:b.restitution};});
  freeDriftJ+=totalEnergy(s.bodies,s.gravityMps2)-start;
  mark('flightMs');const cs=[],pairs=worldPairs(s.bodies,charge),batch=new Map();
  if(acceleratorScope?.geometryBatch){const entries=[];for(let i=0;i<pairs.length;i++){const [x,y]=pairs[i],a=s.bodies[x],b=s.bodies[y];if(a.shape.kind!=='box'||b.shape.kind!=='box')continue;const aa=bodyAxes(a),bb=bodyAxes(b);entries.push({i,d:sub(b.positionM,a.positionM),aa,bb,ha:a.shape.halfM,hb:b.shape.halfM,candidates:[...aa,...bb,...aa.flatMap(x=>bb.map(y=>cross(x,y)))].filter(x=>norm(x)>=1e-10).map(unit)});}const out=continuumBatchBoxSat(acceleratorScope.mode,entries);if(out){acceleratorScope.batchCalls++;acceleratorScope.batchPairs+=entries.length;acceleratorScope.satCalls+=entries.length;out.forEach((v,i)=>batch.set(pairs[entries[i].i],v));}}
  for(const pair of pairs){const [i,j]=pair;charge(16);const a=s.bodies[i],b=s.bodies[j];for(const c of (isConvexPair(a,b)?convexPair(a,b,charge).points:manifold(a,b,batch.get(pair)))){check(c.depthM<=maxDepthFraction*Math.min(size(a),size(b)),'penetration guard');peakDepthM=Math.max(peakDepthM,c.depthM);const ra=sub(c.pointM,a.positionM),rb=sub(c.pointM,b.positionM),vn=dot(relative(a,b,ra,rb),c.normal);cs.push({i,j,...c,ra,rb,target:vn<-.1?-Math.min(a.restitution,b.restitution)*vn:0,jn:0,jt:zero(),mu:Math.sqrt(a.friction*b.friction),...(numericScope?{normalMass:compiledMass(a,b,ra,rb,c.normal)}:{})});}}
  points+=cs.length;const ke=totalEnergy(s.bodies,s.gravityMps2);mark('contactsMs');
  const frictionBefore=new Map();
  if(frictionPairs.size)for(const c of cs){
   const a=s.bodies[c.i],b=s.bodies[c.j],p=frictionPairs.get(JSON.stringify([a.id,b.id].sort()));
   if(!p)continue;
   const isA=a.id===p.toolBodyId,tool=isA?a:b,anchor=localAnchor(tool,isA?c.ra:c.rb),normal=localAnchor(tool,mul(c.normal,isA?1:-1));
   const axis=[0,1,2].sort((i,j)=>Math.abs(normal[j])-Math.abs(normal[i])||i-j)[0],sign=normal[axis]>=0?1:-1;
   frictionBefore.set(c,{p,anchor,axis,sign,t:tangential(relative(a,b,c.ra,c.rb),c.normal)});
  }
  if(persistent){
   const byPair=new Map();for(const x of cache){const key=JSON.stringify([x.a,x.b]);if(!byPair.has(key))byPair.set(key,[]);byPair.get(key).push(x);}
   const used=new Set();
   for(const c of cs){let a=s.bodies[c.i],b=s.bodies[c.j];const {ra,rb,normal:n}=c;
    c.anchorA=localAnchor(a,ra);c.anchorB=localAnchor(b,rb);
    const vn=dot(relative(a,b,ra,rb),n);
    if(!oldH||c.target!==0||vn>1e-6||vn<-.1)continue;
    const tolerance=Math.min(.01,.05*Math.min(size(a),size(b)));
    let best=null,score=Infinity;
    for(const x of byPair.get(JSON.stringify([a.id,b.id]))??[]){charge(1);if(used.has(x)||dot(x.normal,n)<.99)continue;const da=norm(sub(x.anchorA,c.anchorA)),db=norm(sub(x.anchorB,c.anchorB));if(da<=tolerance&&db<=tolerance&&da+db<score){score=da+db;best=x;}}
    if(!best)continue;used.add(best);
    // Warm impulses are guesses only. Bound by previous scaled impulse and a current
    // local normal-velocity correction; avoid injecting unbounded stale impulses.
    const ratio=h/oldH;if(ratio<.5||ratio>2)continue;
    c.jn=Math.min(best.jn*ratio,Math.max(0,-vn/(c.normalMass??effective(a,b,ra,rb,n))));
    if(c.jn<=0)continue;
    let jt=sub(best.jt,mul(n,dot(best.jt,n)));jt=mul(jt,ratio);const cap=c.mu*c.jn,l=norm(jt);if(l>cap)jt=mul(jt,cap/l);
    c.jt=jt;const j=add(mul(n,c.jn),jt);s.bodies[c.i]=apply(a,ra,mul(j,-1));s.bodies[c.j]=apply(b,rb,j);warmMatches++;
   }
   warmEnergyChangeJ+=totalEnergy(s.bodies,s.gravityMps2)-ke;
  }
  mark('warmStartMs');const ars=sweep?.articulated?angularRows(s.bodies,grips,h,indices):[];
  const gs=grips?gripRows(s.bodies,grips,h,gripStats,charge,indices):[];
  const js=jointRows(s.bodies,sweep?.joints,h,jointStats,charge,indices,sweep?.equilibrium);
  if(sweep?.jointWarmCache)warmJointRows(s.bodies,js,sweep.jointWarmCache,jointWarmStats,charge);
  const groups=sweep?.islands?constraintIslands(s.bodies,cs,gs,ars,js,charge):null;
  if(groups&&sweep.islandIterationRequests){for(const g of groups){g.iterationBudget=Math.max(...g.bodies.map(i=>Object.hasOwn(sweep.islandIterationRequests,s.bodies[i].id)?sweep.islandIterationRequests[s.bodies[i].id]:iterations));}}
  if(groups&&sweep.islandIterationRequests){const snapshot=groups.map(g=>({bodyIds:g.bodies.map(i=>s.bodies[i].id),iterations:g.iterationBudget}));islandStats.lastPartition=snapshot;islandStats.maxRequestedIterations=Math.max(islandStats.maxRequestedIterations??0,...snapshot.map(g=>g.iterations));islandStats.localSkippedPasses??=0;
  }
  if(groups&&s.populationProfile==='scala-v1'){
   const snapshot=groups.map(g=>({bodyIds:g.bodies.map(i=>s.bodies[i].id),iterations:g.iterationBudget??iterations}));
   islandStats.lastPartition=snapshot;islandStats.rowPasses??=0;islandStats.bodyRowShares??=Object.create(null);
   const p=JSON.stringify(snapshot.map(g=>g.bodyIds));islandStats.partitionBuilds=(islandStats.partitionBuilds??0)+1;islandStats.partitionChanges=(islandStats.partitionChanges??0)+Number(islandStats.partitionSignature!==undefined&&islandStats.partitionSignature!==p);islandStats.partitionSignature=p;
   for(const g of groups){g.rowCount=g.rows.reduce((n,r)=>n+r.length,0);g.executedPasses=0;}
  }
  if(groups){islandStats.islandsBuilt+=groups.length;for(const g of groups)islandStats.maxMobileBodies=Math.max(islandStats.maxMobileBodies,g.bodies.length);}
  mark('rowsMs');
  const contactPass=c=>{charge(1);let a=s.bodies[c.i],b=s.bodies[c.j];const {ra,rb,normal:n}=c;
   let v=relative(a,b,ra,rb);const next=Math.max(0,c.jn+(c.target-dot(v,n))/(c.normalMass??effective(a,b,ra,rb,n))),j=mul(n,next-c.jn);c.jn=next;a=apply(a,ra,mul(j,-1));b=apply(b,rb,j);
   v=relative(a,b,ra,rb);const t=sub(v,mul(n,dot(v,n))),speed=norm(t);let jt=c.jt;if(speed>1e-14){const u=unit(t);jt=sub(jt,mul(u,speed/effective(a,b,ra,rb,u)));}const cap=c.mu*c.jn,l=norm(jt);if(l>cap)jt=mul(jt,cap/l);const dj=sub(jt,c.jt);c.jt=jt;a=apply(a,ra,mul(dj,-1));b=apply(b,rb,dj);s.bodies[c.i]=a;s.bodies[c.j]=b;
  };
  const pass=rows=>{
   for(const c of rows[0])contactPass(c);
   for(const c of rows[1])solveGrip(s.bodies,c,gripStats.get(c.g.id),charge);
   for(const c of rows[2])if(c.g.status==='active')solveAngular(s.bodies,c,charge);
   for(const c of rows[3])solveJoint(s.bodies,c,charge);
  };
  const hasGrips=gs.length>0||ars.length>0,packed=sweep?.kernel?.startsWith('nucleus'),gripPacked=!!acceleratorScope&&packedGripAvailable(sweep?.kernel),gripFallback=packed&&hasGrips&&!!acceleratorScope&&!gripPacked;
  if(gripFallback)packedStats.gripFallbackSubsteps++;
  if(packed&&!gripFallback){
   check(!hasGrips||gripPacked,'NUCLEUS active grips unsupported');
   const activeAngular=ars.filter(c=>c.g.status==='active');
   charge(16*s.bodies.length+64*(cs.length+gs.length+activeAngular.length+js.length)+iterations*(cs.length+gs.length+activeAngular.length+4*js.length));
   const p=packNativeConstraints(s.bodies,cs,js,inverseI,acceleratorScope?.workspace,sweep.kernel,gs,activeAngular,sweep.equilibrium),execution=solvePackedConstraints(p,iterations,sweep.kernel);if(execution){packedStats.parallelIslands+=execution.islands;packedStats.workerBatches+=execution.workerBatches;packedStats.workerCopiedBytes+=execution.copiedBytes??0;packedStats.workerSharedBytes+=execution.sharedBytes??0;if(execution.batchLoads){packedStats.maxBatchLoad=Math.max(packedStats.maxBatchLoad??0,...execution.batchLoads);packedStats.batchLoadSum=(packedStats.batchLoadSum??0)+execution.batchLoads.reduce((n,x)=>n+x,0);}}unpackNativeConstraints(p,s.bodies,cs,js,gs,activeAngular,gripStats);packedStats.gripRows+=gs.length+activeAngular.length;
   packedStats.substeps++;packedStats.rows+=p.m;packedStats.packedBytes=Math.max(packedStats.packedBytes,p.state.byteLength+p.rows.byteLength+(p.bias?.byteLength??0));packedStats.iterations+=iterations;
  }else for(let iter=0;iter<iterations;iter++){
   if(!groups){pass([cs,gs,ars,js]);continue;}
   for(const g of groups){
    if(g.iterationBudget!==undefined&&iter>=g.iterationBudget){islandStats.localSkippedPasses++;continue;}
    if(g.asleep){islandStats.skippedPasses++;continue;}
    islandStats.passes++;
    if(g.rowCount!==undefined)g.executedPasses++;
    const canSleep=sweep.exactSleep&&!g.rows[1].length&&!g.rows[2].length;
    if(canSleep&&numericScope&&!g.scratch){const n=6*g.bodies.length+4*g.rows[0].length+7*g.rows[3].length;g.scratch=[new Float64Array(n),new Float64Array(n)];}
    const before=canSleep?islandSnapshot(s.bodies,g,g.scratch?.[0]):null;
    pass(g.rows);
    if(before){charge(g.bodies.length+g.rows[0].length+g.rows[3].length);const after=islandSnapshot(s.bodies,g,g.scratch?.[1]);if(before.every((x,i)=>Object.is(x,after[i]))){g.asleep=true;islandStats.fixedPointIslands++;}}
    const tol=sweep.residual;if(!g.asleep&&tol&&iter+1>=tol.minIterations&&!g.rows[1].length&&!g.rows[2].length){const x=constraintResidual(s.bodies,g,charge);residualStats.checks++;if(x.linearMps<=tol.linearMps&&x.angularRadps<=tol.angularRadps&&x.frictionImpulseNs<=tol.frictionImpulseNs){g.asleep=true;residualStats.stoppedIslands++;residualStats.maxAcceptedLinearMps=Math.max(residualStats.maxAcceptedLinearMps,x.linearMps);residualStats.maxAcceptedAngularRadps=Math.max(residualStats.maxAcceptedAngularRadps,x.angularRadps);residualStats.maxAcceptedFrictionImpulseNs=Math.max(residualStats.maxAcceptedFrictionImpulseNs,x.frictionImpulseNs);}}
   }
  }
  if(groups&&s.populationProfile==='scala-v1')for(const g of groups){
   const rows=g.rowCount*g.executedPasses,share=rows/g.bodies.length;islandStats.rowPasses+=rows;
   for(const i of g.bodies){const id=s.bodies[i].id;islandStats.bodyRowShares[id]=(islandStats.bodyRowShares[id]??0)+share;}
  }
  if(sweep?.jointWarmCache)storeJointRows(js,sweep.jointWarmCache);
  if(sweep?.equilibrium)for(const c of js){const st=equilibriumStats.get(c.j.id)??{jointId:c.j.id,ownerBody:c.j.ownerBody,positiveJ:0,signedJ:0,peakLinearTargetMps:0,peakAngularTargetRadps:0};st.positiveJ+=c.bias.positiveJ;st.signedJ+=c.bias.signedJ;st.peakLinearTargetMps=Math.max(st.peakLinearTargetMps,norm(c.bias.linear));st.peakAngularTargetRadps=Math.max(st.peakAngularTargetRadps,norm(c.bias.angular));equilibriumStats.set(c.j.id,st);}
  mark('iterationsMs');finishGrips(s.bodies,gs,gripStats,h);finishJoints(s.bodies,js,jointStats,h);
  for(const c of ars){const st=gripStats.get(c.g.id);st.angularConstraintImpulseOnBKgM2ps=add(st.angularConstraintImpulseOnBKgM2ps??zero(),c.lambda);st.peakAngularConstraintTorqueNm=Math.max(st.peakAngularConstraintTorqueNm??0,norm(c.lambda)/h);}
  if(sweep?.observeMobileReactions)for(const c of cs){const a=s.bodies[c.i],b=s.bodies[c.j];if(a.fixed||b.fixed)continue;const key=JSON.stringify([a.id,b.id]),j=add(mul(c.normal,c.jn),c.jt);const st=mobileContactReactions.get(key)??{a:a.id,b:b.id,impulseOnBNs:zero(),impulseMagnitudeSumNs:0};st.impulseOnBNs=add(st.impulseOnBNs,j);st.impulseMagnitudeSumNs+=norm(j);mobileContactReactions.set(key,st);}
  for(const [c,f] of frictionBefore){
   if(c.jn<=0)continue;
   const a=s.bodies[c.i],b=s.bodies[c.j],v=tangential(relative(a,b,c.ra,c.rb),c.normal),mid=mul(add(f.t,v),.5),signed=-dot(c.jt,mid),slip=h*(norm(f.t)+norm(v))*.5;
   const key=JSON.stringify([f.p.toolBodyId,f.p.workpieceBodyId,f.axis,f.sign]),st=frictionStats.get(key)??{...f.p,axis:f.axis,sign:f.sign,loadedRows:0,normalImpulseNs:0,tangentialImpulseMagnitudeNs:0,slipRowSumM:0,positiveWorkProxyJ:0,negativeWorkProxyJ:0,peakSlipSpeedMps:0,anchorMinM:f.anchor.slice(),anchorMaxM:f.anchor.slice()};
   st.loadedRows++;st.normalImpulseNs+=c.jn;st.tangentialImpulseMagnitudeNs+=norm(c.jt);st.slipRowSumM+=slip;st.positiveWorkProxyJ+=Math.max(0,signed);st.negativeWorkProxyJ+=Math.max(0,-signed);st.peakSlipSpeedMps=Math.max(st.peakSlipSpeedMps,norm(f.t),norm(v));
   st.anchorMinM=st.anchorMinM.map((x,i)=>Math.min(x,f.anchor[i]));st.anchorMaxM=st.anchorMaxM.map((x,i)=>Math.max(x,f.anchor[i]));frictionStats.set(key,st);
  }
  if(sweep?.observeReactions)for(const c of cs){const a=s.bodies[c.i],b=s.bodies[c.j];if(a.fixed===b.fixed)continue;const fixed=a.fixed?a:b,mobile=a.fixed?b:a,key=JSON.stringify([fixed.id,mobile.id]),j=mul(add(mul(c.normal,c.jn),c.jt),a.fixed?1:-1);const st=fixedContactReactions.get(key)??{fixedId:fixed.id,mobileId:mobile.id,impulseOnMobileNs:zero(),angularImpulseAboutWorldOriginKgM2ps:zero()};st.impulseOnMobileNs=add(st.impulseOnMobileNs,j);st.angularImpulseAboutWorldOriginKgM2ps=add(st.angularImpulseAboutWorldOriginKgM2ps,cross(c.pointM,j));fixedContactReactions.set(key,st);}
  impulseChangeJ+=totalEnergy(s.bodies,s.gravityMps2)-ke;
  for(const c of cs){const a=s.bodies[c.i],b=s.bodies[c.j];const v=relative(a,b,c.ra,c.rb),vn=dot(v,c.normal),gap=vn-c.target,cap=c.mu*c.jn,jt=norm(c.jt);maxClosingMps=Math.max(maxClosingMps,-vn);maxNormalResidualMps=Math.max(maxNormalResidualMps,c.jn>1e-12?Math.abs(gap):Math.max(0,-gap));maxFrictionExcessNs=Math.max(maxFrictionExcessNs,Math.max(0,jt-cap));if(cap>1e-12&&jt<cap-1e-12)maxStickResidualMps=Math.max(maxStickResidualMps,norm(sub(v,mul(c.normal,vn))));}
  if(persistent){cache=cs.filter(c=>c.target===0&&c.jn>0).map(c=>({a:s.bodies[c.i].id,b:s.bodies[c.j].id,anchorA:c.anchorA,anchorB:c.anchorB,normal:c.normal,jn:c.jn,jt:c.jt}));check(cache.length<=100000,'contact cache cap');oldH=h;}
  mark('telemetryMs');const pe=totalEnergy(s.bodies,s.gravityMps2);
  for(const [i,j] of pairs){charge(16);const a=s.bodies[i],b=s.bodies[j],c=isConvexPair(a,b)?convexPair(a,b,charge).points.reduce((best,p)=>!best||p.depthM>best.depthM?p:best,null):geometry(a,b);if(!c)continue;const wa=a.fixed?0:1/a.massKg,wb=b.fixed?0:1/b.massKg,q=acceleratorScope?.continuum?continuumProjectPair(acceleratorScope.mode,a.positionM,b.positionM,c.normal,wa,wb,c.depthM,slopM):null;if(q){acceleratorScope.projectionCalls++;[a.positionM,b.positionM]=q;}else{const d=.8*Math.max(0,c.depthM-slopM)/(wa+wb);a.positionM=sub(a.positionM,mul(c.normal,d*wa));b.positionM=add(b.positionM,mul(c.normal,d*wb));}}
  projectionChangeJ+=totalEnergy(s.bodies,s.gravityMps2)-pe;
  if(grips){const ids=new Map(s.bodies.map(b=>[b.id,b]));for(const g of grips){if(g.status!=='active')continue;const a=ids.get(g.a),b=ids.get(g.b),gap=norm(sub(add(a.positionM,rotate(a.orientation,g.anchorALocalM)),add(b.positionM,rotate(b.orientation,g.anchorBLocalM))));const st=gripStats.get(g.id);st.peakGapM=Math.max(st.peakGapM,gap);if(gap>g.releaseDistanceM){g.status='lost';g.reason='anchor-separation';}}}
  if(sweep?.joints)jointRows(s.bodies,sweep.joints,h,jointStats,charge,indices);
  s.bodies=s.bodies.map(b=>{if(b[convexData]){validateConvexBody(b);return b;}return worldBody(b);});mark('projectionMs');
 }
 s.timeS=state.timeS+durationS;const after=totalEnergy(s.bodies,s.gravityMps2);if(sweep?.convex)s.bodies=s.bodies.map(b=>{const {[convexData]:data,...plain}=b;return plain;});return {state:s,report:{beforeJ:before,afterJ:after,freeDriftJ,impulseChangeJ,projectionChangeJ,closureJ:after-before-freeDriftJ-impulseChangeJ-projectionChangeJ,peakDepthM,maxClosingMps,maxNormalResidualMps,maxFrictionExcessNs,maxStickResidualMps,points,work,...(profile?{profile}:{}),...(sweep?.islands?{islands:islandStats}:{}),...(sweep?.jointWarmCache?{jointWarm:jointWarmStats}:{}),...(sweep?.residual?{residual:residualStats}:{}),...(sweep?.kernel?.startsWith('nucleus')?{nucleus:packedStats}:{}),...(persistent?{warmMatches,warmEnergyChangeJ}: {}),...(sweep?{actualSteps,linearQueries,boundedPairs,impactCandidates,minStepS}: {}),...(sweptTailRepartitions?{sweptTailRepartitions}:{}),...(sweep?.broadphase?{sweepPairs}:{}),...(sweep?.joints?{joints:[...jointStats.values()]}:{}),...(sweep?.equilibrium?{equilibrium:[...equilibriumStats.values()]}:{}),...(sweep?.observeMobileReactions?{mobileContactReactions:[...mobileContactReactions.values()]}:{}),...(frictionPairs.size?{toolFriction:[...frictionStats.values()]}:{}),...(sweep?.observeReactions?{fixedContactReactions:[...fixedContactReactions.values()]}:{}),...(grips?{grips:[...gripStats.values()].map(st=>({...st,status:grips.find(g=>g.id===st.id).status}))}:{})},...(persistent?{cache,lastStepS:oldH}:{}),...(grips?{grips}:{})};
}
function localAnchor(b,r){return rotate([b.orientation[0],...mul(b.orientation.slice(1),-1)],r);}
export function stepRigidWorld(state,options){return stepRigidWorldCore(state,options);}
export function createPersistentRigidWorld(config){return {...createRigidWorld(config),version:2,cache:[],lastStepS:0};}
export function stepPersistentRigidWorld(state,options,sweep=null){
 check(state?.version===2&&Array.isArray(state.cache)&&state.cache.length<=100000&&num(state.lastStepS,0,1),'persistent state');
 const ids=new Set(state.bodies.map(b=>b.id));
 for(const c of state.cache){check(c&&ids.has(c.a)&&ids.has(c.b)&&c.a!==c.b&&vec(c.anchorA)&&vec(c.anchorB)&&vec(c.normal,3,-1,1)&&Math.abs(norm(c.normal)-1)<1e-8&&num(c.jn,0,1e15)&&vec(c.jt,3,-1e15,1e15),'contact cache');}
 const out=stepRigidWorldCore({...state,version:1},options,state,sweep);
 return {state:{...out.state,version:2,cache:out.cache,lastStepS:out.lastStepS,...(out.grips?{grips:out.grips}:{})},report:out.report};
}
export const persistentWorldPort=Object.freeze({version:2,create:createPersistentRigidWorld,step:stepPersistentRigidWorld,manifold:rigidManifold});
export const orientedWorldPort=Object.freeze({version:1,create:createRigidWorld,step:stepRigidWorld,manifold:rigidManifold});

export function orientedCandidates(bodies){check(Array.isArray(bodies)&&bodies.length<=2048,'body count');const bs=Array.from(bodies,worldBody);check(new Set(bs.map(b=>b.id)).size===bs.length,'duplicate');let work=0;const pairs=worldPairs(bs,n=>{work+=n;check(work<=20000000,'work cap');});return {pairs,work};}

export function createConvexPersistentWorld(config){const s=makeWorld(config,true);s.bodies=s.bodies.map(b=>{const {[convexData]:data,...plain}=b;return plain;});return {...s,version:2,cache:[],lastStepS:0};}
export function convexWorldManifold(a,b){a=convexWorldBody(a);b=convexWorldBody(b);check(a.id!==b.id,'duplicate');let work=0;return isConvexPair(a,b)?convexPair(a,b,n=>{work+=n;check(work<=20000000,'work cap');}).points:manifold(a,b);}

export function mixedRigidInertia(body){
 if(body.shape?.kind!=='convex')return rigidInertia(body);
 const b=convexWorldBody(body),data=b[convexData],ax=bodyAxes(b);
 return {localKgM2:data.inertia,worldKgM2:axes.map((_,i)=>axes.map((_,j)=>ax.reduce((s,a,k)=>s+ax.reduce((t,c,l)=>t+a[i]*data.inertia[k][l]*c[j],0),0))),angularRadps:omega(b),volumeM3:data.volumeM3};
}
export function mixedRigidEnvelope(body){const b=convexWorldBody(body);return axes.map(n=>radius(b,n));}
export function mixedOrientedCandidates(bodies){check(Array.isArray(bodies)&&bodies.length<=128,'body count');const bs=Array.from(bodies,convexWorldBody);check(new Set(bs.map(b=>b.id)).size===bs.length,'duplicate');let work=0;return {pairs:worldPairs(bs,n=>{work+=n;check(work<=20000000,'work cap');}),work};}

/** Exact directional projection for the represented homogeneous convex rigid body. */
export function mixedRigidProjection(body,direction){
 check(vec(direction,3,-1,1)&&Math.abs(norm(direction)-1)<=1e-8,'unit projection direction');
 const b=convexWorldBody(body),centre=dot(b.positionM,direction);
 if(b[convexData]){const p=b[convexData].v.map(v=>dot(rotate(b.orientation,v),direction));return {minM:centre+Math.min(...p),maxM:centre+Math.max(...p)};}
 const h=radius(b,direction);return {minM:centre-h,maxM:centre+h};
}

/** FUNDAMENTA: instantaneous mass-metric projection onto collective rigid motion.
 * Mobile bodies only; no constraint solve, mutation, or stability certificate. */
export function observeCollectiveRigidMotion(bodies){
 check(Array.isArray(bodies)&&bodies.length>0&&bodies.length<=128,'collective body count');
 const bs=Array.from(bodies,b=>{check(b&&b.fixed===false,'collective mobile bodies only');return {b,I:mixedRigidInertia(b)};});
 check(new Set(bs.map(({b})=>b.id)).size===bs.length,'duplicate collective body');
 const massKg=bs.reduce((s,{b})=>s+b.massKg,0);
 const weighted=k=>mul(bs.reduce((s,{b})=>add(s,mul(b[k],b.massKg)),zero()),1/massKg);
 const centreOfMassM=weighted('positionM'),centreVelocityMps=weighted('velocityMps');
 const tensor=axes.map(()=>zero()),L=zero();
 const entries=bs.map(({b,I})=>{
  const r=sub(b.positionM,centreOfMassM),v=sub(b.velocityMps,centreVelocityMps),r2=dot(r,r);
  const orbital=cross(r,mul(v,b.massKg));
  for(let i=0;i<3;i++){L[i]+=b.angularMomentum[i]+orbital[i];for(let j=0;j<3;j++)tensor[i][j]+=I.worldKgM2[i][j]+b.massKg*((i===j?r2:0)-r[i]*r[j]);}
  return {b,I,r,v};
 });
 const angularRadps=solveSmallLinear(tensor,L);check(angularRadps&&angularRadps.every(Number.isFinite),'collective inertia ill-conditioned');
 const mv=(A,v)=>A.map(row=>dot(row,v));
 const translationJ=.5*massKg*dot(centreVelocityMps,centreVelocityMps),rotationJ=.5*dot(L,angularRadps);
 let totalJ=0,relativeJ=0;const residualLinearMomentumNs=zero(),residualAngularMomentumKgM2ps=zero();
 const residuals=entries.map(({b,I,r,v})=>{
  const dv=sub(v,cross(angularRadps,r)),dw=sub(I.angularRadps,angularRadps);
  const localJ=.5*b.massKg*dot(dv,dv)+.5*dot(dw,mv(I.worldKgM2,dw));
  totalJ+=.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*dot(b.angularMomentum,I.angularRadps);relativeJ+=localJ;
  const p=mul(dv,b.massKg),l=add(cross(r,p),mv(I.worldKgM2,dw));
  for(let i=0;i<3;i++){residualLinearMomentumNs[i]+=p[i];residualAngularMomentumKgM2ps[i]+=l[i];}
  return {id:b.id,relativeVelocityMps:dv,relativeAngularRadps:dw,relativeKineticJ:localJ};
 });
 const energyResidualJ=totalJ-translationJ-rotationJ-relativeJ;
 check([totalJ,translationJ,rotationJ,relativeJ,energyResidualJ,...residualLinearMomentumNs,...residualAngularMomentumKgM2ps].every(Number.isFinite),'collective nonfinite result');
 return {massKg,centreOfMassM,centreVelocityMps,angularRadps,inertiaKgM2:tensor,angularMomentumKgM2ps:L,totalKineticJ:totalJ,collectiveTranslationJ:translationJ,collectiveRotationJ:rotationJ,relativeKineticJ:relativeJ,energyResidualJ,residualLinearMomentumNs,residualAngularMomentumKgM2ps,residuals};
}

/** FUNDAMENTA: mass-metric projection for explicit homogeneous bilateral rows.
 * Common world point (point row) or relative angular velocity (angular row).
 * Diagnostic only: no position correction, unilateral contact, motor or force cap. */
export function observeConstraintCompatibleMotion(bodies,rows){
 check(Array.isArray(bodies)&&bodies.length>0&&bodies.length<=32,'compatibility body count');
 check(Array.isArray(rows)&&rows.length<=64,'compatibility row count');
 const bs=Array.from(bodies,b=>b?.shape?.kind==='convex'?convexWorldBody(b):normalize(b)),ids=new Map(bs.map((b,i)=>[b.id,i]));
 check(ids.size===bs.length,'duplicate compatibility body');
 const n=6*bs.length,dof=6*bs.filter(b=>!b.fixed).length;
 const velocity=bs.flatMap(b=>[...b.velocityMps,...omega(b)]);
 const inv=q=>bs.flatMap((b,i)=>b.fixed?[0,0,0,0,0,0]:[...mul(q.slice(6*i,6*i+3),1/b.massKg),...inverseI(b,q.slice(6*i+3,6*i+6))]);
 const rowData=Array.from(rows,r=>{
  check(r&&['point','angular'].includes(r.kind)&&ids.has(r.a)&&ids.has(r.b)&&r.a!==r.b&&vec(r.direction,3,-1,1)&&Math.abs(norm(r.direction)-1)<=1e-8,'compatibility row');
  const i=ids.get(r.a),j=ids.get(r.b),a=bs[i],b=bs[j];
  check(!(a.fixed&&b.fixed),'compatibility immobile row');
  const d=unit(r.direction),q=Array(n).fill(0);
  let packed;if(r.kind==='point'){check(vec(r.pointM),'compatibility point');packed=packDirectionalJacobian(sub(r.pointM,a.positionM),sub(r.pointM,b.positionM),d);}
  else packed=[0,0,0,...mul(d,-1),0,0,0,...d];
  for(let k=0;k<6;k++){q[6*i+k]=packed[k];q[6*j+k]=packed[6+k];}
  const z=inv(q),scale=Math.sqrt(dot(q,z));check(Number.isFinite(scale)&&scale>0,'compatibility mobility');
  return {q,scale};
 });
 // Reorthogonalized, mobility-normalized row basis. A separate rank audit
 // is needed because redundant rows are normal in multi-point constraints.
 const basis=[],dependentRows=[];
 for(const [index,{q,scale}] of rowData.entries()){
  let u=mul(q,1/scale);
  for(let pass=0;pass<2;pass++)for(const e of basis)u=sub(u,mul(e.q,dot(u,e.z)));
  const z=inv(u),length=Math.sqrt(dot(u,z));check(Number.isFinite(length),'compatibility rank');
  if(length<=1e-10){dependentRows.push(index);continue;}
  basis.push({q:mul(u,1/length),z:mul(z,1/length)});
 }
 const removed=Array(n).fill(0),dual=Array(n).fill(0);
 for(const e of basis){const c=dot(e.q,velocity);for(let i=0;i<n;i++){removed[i]+=c*e.z[i];dual[i]+=c*e.q[i];}}
 const compatible=sub(velocity,removed),kinetic=velocity=>bs.reduce((s,b,i)=>{
  if(b.fixed)return s;const v=velocity.slice(6*i,6*i+3),w=velocity.slice(6*i+3,6*i+6);
  // Use the native world inertia, including full convex tensor.
  const I=mixedRigidInertia(b).worldKgM2;return s+.5*b.massKg*dot(v,v)+.5*dot(w,I.map(row=>dot(row,w)));
 },0);
 const totalKineticJ=bs.reduce((s,b)=>s+energy(b),0),compatibleKineticJ=kinetic(compatible),incompatibleKineticJ=.5*dot(removed,dual),energyResidualJ=totalKineticJ-compatibleKineticJ-incompatibleKineticJ;
 const rates=rowData.map(({q,scale})=>({before:dot(q,velocity),after:dot(q,compatible),normalizedResidual:dot(q,compatible)/scale}));
 const maxNormalizedResidual=rates.reduce((s,r)=>Math.max(s,Math.abs(r.normalizedResidual)),0),energyScale=Math.max(Math.sqrt(2*totalKineticJ),1e-30);
 check([totalKineticJ,compatibleKineticJ,incompatibleKineticJ,energyResidualJ,maxNormalizedResidual,...compatible,...dual].every(Number.isFinite)&&incompatibleKineticJ>=0,'compatibility nonfinite result');
 check(maxNormalizedResidual<=1e-8*energyScale&&Math.abs(energyResidualJ)<=1e-8*Math.max(totalKineticJ,1e-60),'compatibility numerical residual');
 return {rank:basis.length,accessibleDof:dof-basis.length,dependentRows,rates,maxNormalizedResidual,totalKineticJ,compatibleKineticJ,incompatibleKineticJ,energyResidualJ,bodies:bs.map((b,i)=>({id:b.id,fixed:b.fixed,compatibleVelocityMps:compatible.slice(6*i,6*i+3),compatibleAngularRadps:compatible.slice(6*i+3,6*i+6),linearImpulseNs:mul(dual.slice(6*i,6*i+3),-1),angularImpulseKgM2ps:mul(dual.slice(6*i+3,6*i+6),-1)}))};
}
