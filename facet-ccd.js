// Finite linear sphere vs closed static triangle; geometry query, not an impulse solver.
import {linearRadiusEntry} from './linear-distance.js';
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS FACET CCD: '+msg);};
const finite=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const vec=(v,limit)=>Array.isArray(v)&&v.length===3&&v.every(x=>finite(x,-limit,limit));
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
// Intersect the time interval with x + vt >= 0.
function halfspace(range,x,v){
 if(range===null)return null;
 if(v===0)return x>=0?range:null;
 const cut=-x/v,lo=v>0?Math.max(range[0],cut):range[0],hi=v<0?Math.min(range[1],cut):range[1];
 return lo<=hi?[lo,hi]:null;
}
function triangleFrame(triangleM){
 req(Array.isArray(triangleM)&&triangleM.length===3&&triangleM.every(p=>vec(p,1e9)),'triangle metric coordinates');
 const [a,b,c]=triangleM,e=sub(b,a),f=sub(c,a),length=Math.max(norm(e),norm(f),norm(sub(c,b)));
 req(length>=1e-9,'triangle extent');
 const raw=cross(mul(e,1/length),mul(f,1/length)),size=norm(raw);req(size>=1e-12,'degenerate or ill-conditioned triangle');
 return {a,n:mul(raw,1/size),ps:[[0,0,0],e,f]};
}
/** Sphere against a closed (two-sided) triangle, constant translation only.
 * Feature windows cover face interior, finite edges and vertices.
 * Float64 candidate; not an interval-certified exclusion or response. */
export function linearSphereTriangleTimeOfImpact({originM,velocityMps,radiusM,durationS,triangleM}={}){
 req(vec(originM,1e9)&&vec(velocityMps,1e3)&&finite(radiusM,1e-6,1e3)&&finite(durationS,1e-9,10),'sphere query bounds');
 const {a,n,ps}=triangleFrame(triangleM),r=radiusM,v=velocityMps,p=sub(originM,a),T=durationS;
 const candidates=[];
 const put=(t,feature,index)=>{if(t!==null&&Number.isFinite(t)&&t>=0&&t<=T)candidates.push({timeS:t,feature,index});};
 // Face: orthogonal projection is inside all three oriented edge halfspaces.
 const dn=dot(n,p),vn=dot(n,v);
 let w=halfspace([0,T],r-dn,-vn);w=halfspace(w,r+dn,vn);
 for(let i=0;i<3;i++){const u=sub(ps[(i+1)%3],ps[i]),inward=cross(n,mul(u,1/norm(u)));w=halfspace(w,dot(inward,sub(p,ps[i])),dot(inward,v));}
 if(w!==null)put(w[0],'face',null);
 // Edge cylinders restricted to the finite edge, not its infinite extension.
 for(let i=0;i<3;i++){
  const start=ps[i],edge=sub(ps[(i+1)%3],start),L=norm(edge),u=mul(edge,1/L),rel=sub(p,start),x=dot(rel,u),speed=dot(v,u);
  let window=halfspace([0,T],x,speed);window=halfspace(window,L-x,-speed);
  if(window!==null)put(linearRadiusEntry(sub(rel,mul(u,x)),sub(v,mul(u,speed)),r,...window),'edge',i);
 }
 for(let i=0;i<3;i++)put(linearRadiusEntry(sub(p,ps[i]),v,r,0,T),'vertex',i);
 candidates.sort((a,b)=>a.timeS-b.timeS||({face:0,edge:1,vertex:2}[a.feature]-{face:0,edge:1,vertex:2}[b.feature])||(a.index??-1)-(b.index??-1));
 const best=candidates[0]??null;
 return {version:1,status:best===null?'clear':best.timeS===0?'initial-contact':'impact',timeS:best?.timeS??null,feature:best?.feature??null,featureIndex:best?.index??null,numericEvaluation:'Float64-feature-windows-not-certified',physicalEvaluation:'no-force-or-response'};
}

/** Translating capsule vs closed static triangle. Feature windows: endpoint/triangle,
 * vertex/segment, interior edge/edge. A segment piercing the face at t=0 is explicit.
 * Near-parallel edge interiors are refused as indeterminate; no certified clear claim. */
export function linearCapsuleTriangleTimeOfImpact({startM,endM,velocityMps,radiusM,durationS,triangleM}={}){
 req(vec(startM,1e9)&&vec(endM,1e9)&&vec(velocityMps,1e3)&&finite(radiusM,1e-6,1e3)&&finite(durationS,1e-9,10),'capsule query bounds');
 const {a,n,ps}=triangleFrame(triangleM),p=sub(startM,a),axis=sub(endM,startM),L=norm(axis),v=velocityMps,r=radiusM,T=durationS;
 if(L===0)return {...linearSphereTriangleTimeOfImpact({originM:startM,velocityMps:v,radiusM:r,durationS:T,triangleM}),capsuleFeature:'point'};
 req(L>=1e-9&&L<=1e4,'capsule axis extent');
 const u=mul(axis,1/L),hits=[];let uncertain=false;
 const put=(t,feature,index,capsuleFeature)=>{if(t!==null&&Number.isFinite(t)&&t>=0&&t<=T)hits.push({timeS:t,feature,featureIndex:index,capsuleFeature});};
 // Initial segment/face intersection, including a coplanar segment.
 let initial=halfspace([0,L],dot(n,p),dot(n,u));initial=halfspace(initial,-dot(n,p),-dot(n,u));
 for(let i=0;i<3;i++){const e=sub(ps[(i+1)%3],ps[i]),inward=cross(n,mul(e,1/norm(e)));initial=halfspace(initial,dot(inward,sub(p,ps[i])),dot(inward,u));}
 if(initial!==null)put(0,'face',null,'axis');
 for(const [j,originM] of [startM,endM].entries()){
  const x=linearSphereTriangleTimeOfImpact({originM,velocityMps:v,radiusM:r,durationS:T,triangleM});
  put(x.timeS,x.feature,x.featureIndex,j===0?'start':'end');
 }
 // Triangle vertex against the interior of the translating capsule axis.
 for(let i=0;i<3;i++){
  const rel=sub(p,ps[i]),x=-dot(rel,u),speed=-dot(v,u);
  let window=halfspace([0,T],x,speed);window=halfspace(window,L-x,-speed);
  if(window!==null)put(linearRadiusEntry(add(rel,mul(u,x)),add(v,mul(u,speed)),r,...window),'vertex',i,'axis');
 }
 // Closest points on two nonparallel infinite lines, restricted to both finite segments.
 for(let i=0;i<3;i++){
  const b=ps[i],e=sub(ps[(i+1)%3],b),M=norm(e),w=mul(e,1/M),normal=cross(u,w),s2=dot(normal,normal);
  if(s2===0)continue; // parallel segment closest distance is attained by an endpoint of one segment
  if(s2<1e-20){uncertain=true;continue;}
  const rel=sub(p,b),param=x=>[-dot(cross(x,w),normal)/s2,-dot(cross(x,u),normal)/s2];
  const [s,t]=param(rel),[ds,dt]=param(v);
  let window=halfspace([0,T],s,ds);window=halfspace(window,L-s,-ds);window=halfspace(window,t,dt);window=halfspace(window,M-t,-dt);
  if(window!==null){
   const un=mul(normal,1/Math.sqrt(s2));
   put(linearRadiusEntry([dot(rel,un)],[dot(v,un)],r,...window),'edge',i,'axis');
  }
 }
 hits.sort((a,b)=>a.timeS-b.timeS);
 const best=hits[0]??null;
 return {version:1,status:best?.timeS===0?'initial-contact':uncertain?'indeterminate':best?'impact':'clear',
 timeS:uncertain&&best?.timeS!==0?null:best?.timeS??null,candidateTimeS:best?.timeS??null,
 feature:best?.feature??null,featureIndex:best?.featureIndex??null,capsuleFeature:best?.capsuleFeature??null,
 numericEvaluation:'Float64-feature-windows-not-certified',physicalEvaluation:'no-force-or-response'};
}
