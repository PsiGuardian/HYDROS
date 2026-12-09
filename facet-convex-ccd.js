// DYNAMICA: certified SAT for a translating closed convex polyhedron vs a static triangle.
// Exact on supplied binary64 coordinates and times, not on their measurement accuracy.
import {binary64Ticks} from './residuum.js';
import {convexMassProperties} from './convex-contact.js';
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS FACET CONVEX CCD: '+msg);};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,limit)=>Array.isArray(x)&&x.length===3&&Array.from(x).every(v=>num(v,-limit,limit));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0n);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const zero=a=>a.every(x=>x===0n);
const abs=x=>x<0n?-x:x;
function gcd(a,b){a=abs(a);b=abs(b);while(b){[a,b]=[b,a%b];}return a;}
function fraction(n,d){req(d!==0n,'zero denominator');return d<0n?[-n,-d]:[n,d];}
const cmp=(a,b)=>{const x=a[0]*b[1]-b[0]*a[1];return x<0n?-1:x>0n?1:0;};
const reduce=([n,d])=>{const g=gcd(n,d);return [n/g,d/g];};
const timeDen=1n<<1074n;
const bits=new DataView(new ArrayBuffer(8));
function adjacent(x,d){if(x===0)return d>0?Number.MIN_VALUE:-Number.MIN_VALUE;bits.setFloat64(0,x);bits.setBigUint64(0,bits.getBigUint64(0)+BigInt(d*(x>0?1:-1)));return bits.getFloat64(0);}
function bracket(q){
 const [n,d]=reduce(q);
 if(n===0n)return [0,0];
 const ns=Math.max(0,n.toString(2).length-53),ds=Math.max(0,d.toString(2).length-53);
 let x=Number(n>>BigInt(ns))/Number(d>>BigInt(ds))*2**(ns-ds);
 // A very small positive root can underflow to zero; bracket it by exact comparison.
 if(!Number.isFinite(x))throw RangeError('HYDROS FACET CONVEX CCD: projection overflow');
 const compare=t=>cmp([binary64Ticks(t),timeDen],[n,d]);
 let lo=x,hi=x,iterations=0;
 while(compare(lo)>0){req(++iterations<=32,'time projection budget');lo=adjacent(lo,-1);}
 while(compare(hi)<0){req(++iterations<=32,'time projection budget');hi=adjacent(hi,1);}
 return [lo,hi];
}
function edges(faces){const out=new Map();for(const f of faces)for(let i=0;i<3;i++){const a=f[i],b=f[(i+1)%3];out.set(a<b?a+','+b:b+','+a,[a,b]);}return [...out.values()];}
function normal(pts,f){return cross(sub(pts[f[1]],pts[f[0]]),sub(pts[f[2]],pts[f[0]]));}
function bounds(pts,n){let lo=dot(pts[0],n),hi=lo;for(const p of pts.slice(1)){const v=dot(p,n);if(v<lo)lo=v;if(v>hi)hi=v;}return [lo,hi];}
/** Exact closed-set collision window for fixed orientation and constant translation.
 * Local vertex origin is declared by caller; no implicit centre-of-mass recentering.
 * Returns rational seconds and a binary64 enclosure, not a contact manifold. */
export function linearConvexTriangleTimeOfImpact(query={}){return sweep(query,0);}
 /** Conservative possible-contact window for arbitrary rotation about the declared
  * translating origin, assuming the supplied angular-speed upper bound throughout.
  * Inflation is exact and deliberately loose. It cannot certify an impact. */
export function boundRotatingConvexTriangleSweep({maxAngularSpeedRadps,...query}={}){
 req(num(maxAngularSpeedRadps,0,1e4),'angular speed upper bound');
 return sweep(query,maxAngularSpeedRadps,true);
}
function sweep({verticesLocalM,triangles,originM,velocityMps,durationS,triangleM,maxAxes=4096}={},angularSpeed,rotating=false){
 req(vec(originM,1e9)&&vec(velocityMps,1e3)&&num(durationS,1e-9,10),'query bounds');
 req(Array.isArray(triangleM)&&triangleM.length===3&&triangleM.every(p=>vec(p,1e9)),'triangle coordinates');
 req(Number.isSafeInteger(maxAxes)&&maxAxes>=1&&maxAxes<=16384,'axis budget');
 // Reuse the closed convex shape admission; strengthen its orientation with exact predicates.
 convexMassProperties(verticesLocalM,triangles);
 const raw=[...verticesLocalM,originM,velocityMps,...triangleM].map(p=>p.map(binary64Ticks));
 // Cancel the common dyadic scale before integer products.
 let shift=rotating?1044:1074;
 for(const x of raw.flat())if(x!==0n){const a=abs(x),s=(a&-a).toString(2).length-1;shift=Math.min(shift,s);}
 const pts=raw.map(p=>p.map(x=>x>>BigInt(shift)));
 const A=pts.slice(0,verticesLocalM.length),o=pts[A.length],v=pts[A.length+1],B=pts.slice(A.length+2).map(p=>sub(p,o));
 // Every point's rotational displacement is <= min(2R, R*omega*T).
 // L1 radius bounds Euclidean R; outward rounding in common integer units.
 const radius=A.reduce((r,p)=>{const a=p.reduce((s,x)=>s+abs(x),0n);return a>r?a:r;},0n);
 const denom=timeDen*timeDen,numInflation=radius*binary64Ticks(angularSpeed)*binary64Ticks(durationS);
 const ceil=(numInflation+denom-1n)/denom,inflation=ceil<2n*radius?ceil:2n*radius;
 const done=(lo,hi,tests)=>result(lo,hi,tests,rotating,inflation,shift);
 const faceNormals=triangles.map(f=>{const n=normal(A,f);req(!zero(n)&&A.every(p=>dot(n,sub(p,A[f[0]]))<=0n),'exact convex outward face');return n;});
 const nB=normal(B,[0,1,2]);req(!zero(nB),'degenerate triangle');
 const ea=edges(triangles).map(([i,j])=>sub(A[j],A[i])),eb=[sub(B[1],B[0]),sub(B[2],B[1]),sub(B[0],B[2])];
 req(faceNormals.length+1+ea.length*eb.length<=maxAxes,'axis budget');
 let lo=[0n,1n],hi=[binary64Ticks(durationS),timeDen],tests=0;
 const unique=new Set();
 const axes=[...faceNormals,nB,...ea.flatMap(a=>eb.map(b=>cross(a,b)))];
 for(let n of axes){
  if(zero(n))continue;
  const g=n.reduce(gcd,0n);n=n.map(x=>x/g);if(n.find(x=>x!==0n)<0n)n=n.map(x=>-x);
  const key=n.join(',');if(unique.has(key))continue;unique.add(key);tests++;
  const [al,ah]=bounds(A,n),[bl,bh]=bounds(B,n),speed=dot(v,n),margin=inflation*n.reduce((s,x)=>s+abs(x),0n),l=bl-ah-margin,u=bh-al+margin;
  if(speed===0n){if(l>0n||u<0n)return done(null,null,tests);continue;}
  let x=fraction(l,speed),y=fraction(u,speed);if(cmp(x,y)>0)[x,y]=[y,x];
  if(cmp(x,lo)>0)lo=x;if(cmp(y,hi)<0)hi=y;
  if(cmp(lo,hi)>0)return done(null,null,tests);
 }
 return done(lo,hi,tests);
}
function result(lo,hi,tests,rotating,inflation,shift){
 const encode=q=>q===null?null:reduce(q).map(String);
 if(rotating)return {version:1,status:lo===null?'certified-clear-under-declared-bound':'possible-contact',
  earliestPossibleRationalS:encode(lo),latestPossibleRationalS:encode(hi),earliestPossibleBracketS:lo===null?null:bracket(lo),
  rotationalDisplacementUpperRationalM:encode([inflation<<BigInt(shift),timeDen]),work:{axisTests:tests},
  numericEvaluation:'exact-conservative-rotation-envelope',physicalEvaluation:'not-an-impact-or-response; angular bound supplied by host'};
 return {version:1,status:lo===null?'clear':lo[0]===0n?'initial-contact':'impact',
 timeRationalS:encode(lo),exitRationalS:encode(hi),timeBracketS:lo===null?null:bracket(lo),
 work:{axisTests:tests},numericEvaluation:'exact-binary64-input-SAT',physicalEvaluation:'no-force-or-response'};
}
