// Linear continuous collision queries for bounded spheres and fixed-orientation cuboids.
// Does not advance a world, apply impulses, or certify rotating/accelerated trajectories.
import {rigidInertia} from './rigid-contact.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS CCD: '+m)};
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a),axes=[[1,0,0],[0,1,0],[0,0,1]];
function rotate(q,v){const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));}
function validate(b){rigidInertia(b);req(b.shape.kind==='sphere'||b.angularMomentum.every(x=>x===0),'rotating box unsupported');return b;}
function result(t,initial=false){return {status:initial?'initial-contact':t===null?'clear':'impact',timeS:t};}
// First root of |p+vt|² <= r² on [lo,hi]. Stable near root, no subtraction
// of nearly equal large roots. Scale relative to closest-approach vector.
function interval(p,v,r,lo,hi){
 const x=add(p,mul(v,lo)),speed=norm(v),d=norm(x);
 if(d<=r)return lo;
 if(speed===0)return null;
 const u=mul(v,1/speed),along=dot(x,u);
 if(along>=0)return null;
 const perp=norm(sub(x,mul(u,along)));
 if(perp>r)return null;
 const half=Math.sqrt(Math.max(0,(r-perp)*(r+perp)));
 const denom=-along+half;
 const dt=denom>0?((d-r)*(d+r)/denom)/speed:Infinity;
 return dt<=hi-lo?lo+Math.max(0,dt):null;
}
function sphereBox(s,b,T){
 const ax=axes.map(v=>rotate(b.orientation,v)),d=sub(s.positionM,b.positionM),dv=sub(s.velocityMps,b.velocityMps);
 const p=ax.map(v=>dot(d,v)),v=ax.map(a=>dot(dv,a)),h=b.shape.halfM,r=s.shape.radiusM;
 // The squared distance to the closed box is piecewise quadratic.
 const cuts=[0,T];for(let i=0;i<3;i++)if(v[i]!==0)for(const edge of [-h[i],h[i]]){const t=(edge-p[i])/v[i];if(t>0&&t<T)cuts.push(t);}
 cuts.sort((a,b)=>a-b);
 for(let j=0;j<cuts.length-1;j++){
  const lo=cuts[j],hi=cuts[j+1],mid=lo+(hi-lo)*.5;
  const x=[],w=[];for(let i=0;i<3;i++){const at=p[i]+v[i]*mid,side=at>h[i]?1:at<-h[i]?-1:0;x.push(side?p[i]-side*h[i]:0);w.push(side?v[i]:0);}
  const t=interval(x,w,r,lo,hi);if(t!==null)return t;
 }
 return null;
}
function boxBox(a,b,T){
 const aa=axes.map(v=>rotate(a.orientation,v)),bb=axes.map(v=>rotate(b.orientation,v)),d=sub(b.positionM,a.positionM),v=sub(b.velocityMps,a.velocityMps);
 let lo=0,hi=T;
 for(const raw of [...aa,...bb,...aa.flatMap(x=>bb.map(y=>cross(x,y)))]){
  const length=norm(raw);if(length<1e-12)continue;const n=mul(raw,1/length);
  const r=aa.reduce((s,x,i)=>s+a.shape.halfM[i]*Math.abs(dot(n,x)),0)+bb.reduce((s,x,i)=>s+b.shape.halfM[i]*Math.abs(dot(n,x)),0);
  const x=dot(d,n),speed=dot(v,n);
  if(speed===0){if(Math.abs(x)>r)return null;continue;}
  const t1=(-r-x)/speed,t2=(r-x)/speed;lo=Math.max(lo,Math.min(t1,t2));hi=Math.min(hi,Math.max(t1,t2));if(lo>hi)return null;
 }
 return lo;
}
export function linearTimeOfImpact(first,second,durationS){
 const a=validate(first),b=validate(second);req(a.id!==b.id&&Number.isFinite(durationS)&&durationS>0&&durationS<=10,'pair or duration');
 let t;if(a.shape.kind==='sphere'&&b.shape.kind==='sphere')t=interval(sub(b.positionM,a.positionM),sub(b.velocityMps,a.velocityMps),a.shape.radiusM+b.shape.radiusM,0,durationS);
 else if(a.shape.kind==='sphere')t=sphereBox(a,b,durationS);
 else if(b.shape.kind==='sphere')t=sphereBox(b,a,durationS);
 else t=boxBox(a,b,durationS);
 return result(t,t===0);
}
export const linearCCDPort=Object.freeze({version:1,timeOfImpact:linearTimeOfImpact});
