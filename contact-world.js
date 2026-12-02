// CONTACT world v1: bounded discrete 3D rigid-body solver, SI units.
// Sphere and axis-aligned box proxies; boxes do not rotate. Sphere spin is dynamic.
const fail=(ok,m)=>{if(!ok)throw new RangeError('HYDROS CONTACT WORLD: '+m)};
const finite=(x,lo,hi)=>typeof x==='number'&&Number.isFinite(x)&&x>=lo&&x<=hi;
const vector=(v,lo=-1e6,hi=1e6)=>Array.isArray(v)&&v.length===3&&Array.from(v).every(x=>finite(x,lo,hi));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a),zero=()=>[0,0,0],axis=(i,s=1)=>[0,1,2].map(j=>j===i?s:0);
const copy=x=>JSON.parse(JSON.stringify(x));
export const CONTACT_WORLD_LIMITS=Object.freeze({bodies:4096,steps:2048,iterations:64,pairs:200000,work:20000000});
const L=CONTACT_WORLD_LIMITS;
function normalize(b){
 fail(b&&typeof b.id==='string'&&b.id.length>0&&b.id.length<=128,'identity');
 fail(typeof b.fixed==='boolean'&&finite(b.massKg,1e-4,1e6)&&vector(b.positionM)&&vector(b.velocityMps,-1e3,1e3)&&vector(b.angularRadps,-1e4,1e4),'body');
 fail(finite(b.friction,0,2)&&finite(b.restitution,0,1),'coefficients');
 let shape;if(b.shape?.kind==='sphere'){fail(finite(b.shape.radiusM,.001,100),'radius');shape={kind:'sphere',radiusM:b.shape.radiusM}}else{
 fail(b.shape?.kind==='box'&&vector(b.shape.halfM,.001,100),'shape');shape={kind:'box',halfM:b.shape.halfM.slice()};}
 fail((!b.fixed||norm(b.velocityMps)===0&&norm(b.angularRadps)===0)&&(shape.kind!=='box'||norm(b.angularRadps)===0),'fixed or locked rotation');
 return {id:b.id,fixed:b.fixed,massKg:b.massKg,positionM:b.positionM.slice(),velocityMps:b.velocityMps.slice(),angularRadps:b.angularRadps.slice(),shape,friction:b.friction,restitution:b.restitution};
}
const half=b=>b.shape.kind==='sphere'?Array(3).fill(b.shape.radiusM):b.shape.halfM;
const inv=b=>b.fixed?0:1/b.massKg;
const invI=b=>b.fixed||b.shape.kind!=='sphere'?0:2.5/(b.massKg*b.shape.radiusM**2);
const bounds=b=>({lo:sub(b.positionM,half(b)),hi:add(b.positionM,half(b))});
function pairsOf(bs,charge=()=>{}){
 const order=bs.map((b,i)=>({i,...bounds(b)})).sort((a,b)=>a.lo[0]-b.lo[0]||a.i-b.i);
 let pairs=[],checks=0;
 for(let i=0;i<order.length;i++)for(let j=i+1;j<order.length;j++){
  charge(1);checks++;const a=order[i],b=order[j];if(b.lo[0]>a.hi[0])break;
  if(bs[a.i].fixed&&bs[b.i].fixed)continue;
  if([1,2].every(k=>a.lo[k]<=b.hi[k]&&b.lo[k]<=a.hi[k])){fail(pairs.length<L.pairs,'pair budget');pairs.push([Math.min(a.i,b.i),Math.max(a.i,b.i)]);}
 }
 pairs.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);return {pairs,checks};
}
export function contactCandidates(bodies){fail(Array.isArray(bodies)&&bodies.length<=L.bodies,'body count');const bs=Array.from(bodies,normalize);fail(new Set(bs.map(b=>b.id)).size===bs.length,'duplicate ID');let work=0;return pairsOf(bs,n=>{work+=n;fail(work<=L.work,'work budget')});}
function geometry(a,b){
 const d=sub(b.positionM,a.positionM);
 if(a.shape.kind==='sphere'&&b.shape.kind==='sphere'){
  const l=norm(d),r=a.shape.radiusM+b.shape.radiusM;if(l>r)return null;
  fail(l>1e-12,'coincident spheres');const n=mul(d,1/l);return {n,depth:r-l,p:add(a.positionM,mul(n,(l+a.shape.radiusM-b.shape.radiusM)/2))};
 }
 if(a.shape.kind==='box'&&b.shape.kind==='box'){
  const aa=bounds(a),bb=bounds(b);const overlap=half(a).map((h,i)=>h+half(b)[i]-Math.abs(d[i]));if(overlap.some(x=>x<0))return null;
  let k=0;for(let i=1;i<3;i++)if(overlap[i]<overlap[k])k=i;
  return {n:axis(k,d[k]>=0?1:-1),depth:overlap[k],p:aa.lo.map((x,i)=>(Math.max(x,bb.lo[i])+Math.min(aa.hi[i],bb.hi[i]))/2)};
 }
 if(a.shape.kind==='box'){const c=geometry(b,a);return c&&{...c,n:mul(c.n,-1)};}
 const box=bounds(b),q=a.positionM.map((x,i)=>Math.max(box.lo[i],Math.min(box.hi[i],x))),v=sub(q,a.positionM),l=norm(v),r=a.shape.radiusM;
 if(l>r)return null;
 fail(l>1e-12,'sphere centre inside box');
 return {n:mul(v,1/l),depth:r-l,p:q};
}
function velocity(b,r){return add(b.velocityMps,cross(b.angularRadps,r));}
function apply(b,r,j){if(b.fixed)return;b.velocityMps=add(b.velocityMps,mul(j,inv(b)));b.angularRadps=add(b.angularRadps,mul(cross(r,j),invI(b)));}
function effective(a,b,ra,rb,n){return inv(a)+inv(b)+invI(a)*dot(cross(ra,n),cross(ra,n))+invI(b)*dot(cross(rb,n),cross(rb,n));}
function energy(bs,g){return bs.reduce((s,b)=>s+(b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+(invI(b)?.5/invI(b)*dot(b.angularRadps,b.angularRadps):0)-b.massKg*dot(g,b.positionM)),0);}
function kinetic(bs){return bs.reduce((s,b)=>s+(b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+(invI(b)?.5/invI(b)*dot(b.angularRadps,b.angularRadps):0)),0);}
export function createContactWorld(config){
 fail(config&&Array.isArray(config.bodies)&&config.bodies.length<=L.bodies&&vector(config.gravityMps2,-100,100),'config');
 const bodies=Array.from(config.bodies,normalize);fail(new Set(bodies.map(b=>b.id)).size===bodies.length,'duplicate ID');
 return {version:1,timeS:0,bodies,gravityMps2:config.gravityMps2.slice()};
}
export function stepContactWorld(state,{durationS,substeps=1,iterations=16,slopM=1e-6,maxPenetrationFraction=.1}={}){
 fail(state?.version===1&&finite(state.timeS,0,1e9),'state');
 const s=createContactWorld(state);s.timeS=state.timeS;
 fail(finite(durationS,1e-8,10)&&Number.isInteger(substeps)&&substeps>=1&&substeps<=L.steps&&Number.isInteger(iterations)&&iterations>=1&&iterations<=L.iterations&&finite(slopM,0,.001)&&finite(maxPenetrationFraction,.001,.2),'step options');
 const h=durationS/substeps;fail(s.timeS+durationS>s.timeS&&s.timeS+durationS<=1e9,'clock');
 let work=0,checks=0,contacts=0,peakDepthM=0,impulseLossJ=0,projectionEnergyJ=0,gravityDriftJ=0;
 const charge=n=>{work+=n;fail(work<=L.work,'work budget')};
 const before=energy(s.bodies,s.gravityMps2);
 for(let k=0;k<substeps;k++){
  charge(s.bodies.length);const start=energy(s.bodies,s.gravityMps2);
  // Conservative travel guard for admitted discrete sampling; not CCD.
  const minHalf=Math.min(...s.bodies.filter(b=>!b.fixed).map(b=>Math.min(...half(b))),...s.bodies.map(b=>Math.min(...half(b))));
  for(const b of s.bodies){if(b.fixed)continue;
   fail((norm(b.velocityMps)+norm(s.gravityMps2)*h)*h<=.1*minHalf,'travel guard: increase substeps');
   b.positionM=add(b.positionM,add(mul(b.velocityMps,h),mul(s.gravityMps2,.5*h*h)));
   b.velocityMps=add(b.velocityMps,mul(s.gravityMps2,h));
  }
  gravityDriftJ+=energy(s.bodies,s.gravityMps2)-start;
  const broad=pairsOf(s.bodies,charge);checks+=broad.checks;const cs=[];
  for(const [i,j] of broad.pairs){charge(1);const a=s.bodies[i],b=s.bodies[j],c=geometry(a,b);if(!c)continue;
   peakDepthM=Math.max(peakDepthM,c.depth);fail(c.depth<=maxPenetrationFraction*Math.min(...half(a),...half(b)),'penetration guard');
   const ra=sub(c.p,a.positionM),rb=sub(c.p,b.positionM),vn=dot(sub(velocity(b,rb),velocity(a,ra)),c.n);
   cs.push({i,j,...c,ra,rb,target:vn<-.05?-Math.min(a.restitution,b.restitution)*vn:0,jn:0,jt:zero(),mu:Math.sqrt(a.friction*b.friction)});
  }
  contacts+=cs.length;
  for(let iter=0;iter<iterations;iter++)for(const c of cs){
   charge(1);const a=s.bodies[c.i],b=s.bodies[c.j],{ra,rb,n}=c;
   const ke=kinetic([a,b]);
   let v=sub(velocity(b,rb),velocity(a,ra));
   const next=Math.max(0,c.jn+(c.target-dot(v,n))/effective(a,b,ra,rb,n));
   const j=mul(n,next-c.jn);c.jn=next;apply(a,ra,mul(j,-1));apply(b,rb,j);
   v=sub(velocity(b,rb),velocity(a,ra));const t=sub(v,mul(n,dot(v,n))),speed=norm(t);
   if(speed>1e-14){const u=mul(t,1/speed);let jt=sub(c.jt,mul(u,speed/effective(a,b,ra,rb,u)));const l=norm(jt),cap=c.mu*c.jn;if(l>cap)jt=mul(jt,cap/l);const dj=sub(jt,c.jt);c.jt=jt;apply(a,ra,mul(dj,-1));apply(b,rb,dj);}
   else if(norm(c.jt)>c.mu*c.jn){const jt=mul(c.jt,c.mu*c.jn/norm(c.jt)),dj=sub(jt,c.jt);c.jt=jt;apply(a,ra,mul(dj,-1));apply(b,rb,dj);}
   impulseLossJ+=ke-kinetic([a,b]);
  }
  // Position projection is explicitly accounted as artificial energy, not physical work or heat.
  const pe=energy(s.bodies,s.gravityMps2);
  for(const c of cs){charge(1);const a=s.bodies[c.i],b=s.bodies[c.j],fresh=geometry(a,b);if(!fresh)continue;const w=inv(a)+inv(b),d=Math.max(0,fresh.depth-slopM)*.8/w; a.positionM=sub(a.positionM,mul(fresh.n,d*inv(a)));b.positionM=add(b.positionM,mul(fresh.n,d*inv(b)));}
  projectionEnergyJ+=energy(s.bodies,s.gravityMps2)-pe;
  for(const b of s.bodies)normalize(b);
 }
 s.timeS=state.timeS+durationS;
 const after=energy(s.bodies,s.gravityMps2);
 return {state:s,report:{beforeJ:before,afterJ:after,impulseLossJ,projectionEnergyJ,gravityDriftJ,energyResidualJ:after-before+impulseLossJ-projectionEnergyJ-gravityDriftJ,physicalEnergyChangeJ:after-before,checks,contacts,peakDepthM,work,substeps,iterations}};
}
export const contactWorldPort=Object.freeze({version:1,create:createContactWorld,step:stepContactWorld,candidates:contactCandidates});
