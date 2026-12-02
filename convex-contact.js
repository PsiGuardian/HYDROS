// Bounded homogeneous convex polyhedra: mass properties, support, GJK, EPA.
// Geometry only; independent of the existing rigid world schemas.
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS CONVEX: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,n=3,l=-1e4,h=1e4)=>Array.isArray(x)&&x.length===n&&Array.from(x).every(v=>num(v,l,h));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=x=>Math.hypot(...x),zero=()=>[0,0,0],unit=x=>mul(x,1/norm(x));
const axes=[[1,0,0],[0,1,0],[0,0,1]];
const mean=vs=>mul(vs.reduce(add,zero()),1/vs.length);
const rotate=(q,v)=>{const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));};
const matrix=()=>axes.map(()=>zero());
export function convexMassProperties(vertices,triangles,massKg=1){
 req(Array.isArray(vertices)&&vertices.length>=4&&vertices.length<=128&&Array.from(vertices).every(v=>vec(v)),'vertices');
 req(Array.isArray(triangles)&&triangles.length>=4&&triangles.length<=252&&num(massKg,1e-6,1e9),'triangles or mass');
 const vs=vertices.map(v=>v.slice()),origin=mean(vs),p=vs.map(v=>sub(v,origin)),scale=Math.max(...p.map(norm));
 req(scale>=1e-4&&scale<=100,'extent');
 const eps=1e-10*scale;
 for(let i=0;i<p.length;i++)for(let j=0;j<i;j++)req(norm(sub(p[i],p[j]))>eps,'duplicate vertices');
 const edges=new Map(),used=new Set();let volume=0,first=zero(),second=matrix();
 for(const f of triangles){
  req(Array.isArray(f)&&f.length===3&&Array.from(f).every(i=>Number.isInteger(i)&&i>=0&&i<p.length)&&new Set(f).size===3,'triangle index');
  const [a,b,c]=f.map(i=>p[i]),normal=cross(sub(b,a),sub(c,a)),area=norm(normal);
  req(area>eps*scale,'degenerate triangle');const n=mul(normal,1/area);
  req(dot(n,a)>eps&&p.every(v=>dot(n,sub(v,a))<=eps),'nonconvex or inward face');
  for(let k=0;k<3;k++){const i=f[k],j=f[(k+1)%3];used.add(i);const key=i<j?i+','+j:j+','+i;const old=edges.get(key)??[0,0];old[0]++;old[1]+=i<j?1:-1;edges.set(key,old);}
  const v=dot(a,cross(b,c))/6;req(v>0,'tetra orientation');volume+=v;
  const s=add(add(a,b),c);first=add(first,mul(s,v/4));
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)second[i][j]+=v*(s[i]*s[j]+a[i]*a[j]+b[i]*b[j]+c[i]*c[j])/20;
 }
 req(used.size===p.length&&[...edges.values()].every(e=>e[0]===2&&e[1]===0),'closed oriented manifold');
 req(volume>1e-10*scale**3&&Number.isFinite(volume),'volume');
 const centre=mul(first,1/volume),cov=second.map((row,i)=>row.map((v,j)=>v/volume-centre[i]*centre[j]));
 const trace=cov[0][0]+cov[1][1]+cov[2][2],I=cov.map((row,i)=>row.map((v,j)=>massKg*((i===j?trace:0)-v)));
 const det=dot(I[0],cross(I[1],I[2]));req(I[0][0]>0&&I[0][0]*I[1][1]-I[0][1]**2>0&&det>0,'positive inertia');
 return {volumeM3:volume,centreOfMassM:add(origin,centre),massKg,inertiaKgM2:I,centredVertices:p.map(v=>sub(v,centre))};
}
export function createConvexShape(vertices,triangles){
 const m=convexMassProperties(vertices,triangles);
 return {kind:'convex',vertices:vertices.map(v=>v.slice()),triangles:triangles.map(f=>f.slice()),volumeM3:m.volumeM3,centreOfMassM:m.centreOfMassM};
}
function body(b){
 req(b&&typeof b.id==='string'&&b.id.length>0&&b.id.length<=128&&vec(b.positionM)&&vec(b.orientation,4,-1,1)&&Math.abs(norm(b.orientation)-1)<1e-9&&num(b.massKg,1e-6,1e9),'body');
 const q=unit(b.orientation),pos=b.positionM.slice();
 if(b.shape?.kind==='sphere'){req(num(b.shape.radiusM,1e-4,100),'sphere radius');return {id:b.id,pos,q,r:b.shape.radiusM,extent:b.shape.radiusM,mass:b.massKg};}
 req(b.shape?.kind==='convex','shape');
 const m=convexMassProperties(b.shape.vertices,b.shape.triangles,b.massKg),vertices=m.centredVertices.map(v=>rotate(q,v));
 return {id:b.id,pos,q,vertices,extent:Math.max(...vertices.map(norm)),mass:b.massKg,properties:m};
}
export function convexBodyInertia(b){
 const x=body(b),I=x.properties?.inertiaKgM2??axes.map((_,i)=>axes.map((_,j)=>i===j?.4*x.mass*x.r*x.r:0)),R=axes.map(v=>rotate(x.q,v));
 return {massKg:x.mass,volumeM3:x.properties?.volumeM3??4*Math.PI*x.r**3/3,localKgM2:I,worldKgM2:axes.map((_,i)=>axes.map((_,j)=>R.reduce((s,a,k)=>s+R.reduce((t,c,l)=>t+a[i]*I[k][l]*c[j],0),0)))};
}
function support(b,d,origin){let v;if(b.r!==undefined)v=mul(unit(d),b.r);else{v=b.vertices[0];for(const p of b.vertices)if(dot(p,d)>dot(v,d))v=p;}return add(sub(b.pos,origin),v);}
function solve(A,b){
 const n=b.length,M=A.map((row,i)=>[...row,b[i]]),scale=Math.max(1e-300,...A.flat().map(Math.abs));
 for(let k=0;k<n;k++){let p=k;for(let i=k+1;i<n;i++)if(Math.abs(M[i][k])>Math.abs(M[p][k]))p=i;
  if(Math.abs(M[p][k])<=1e-13*scale)return null;[M[k],M[p]]=[M[p],M[k]];const q=M[k][k];for(let j=k;j<=n;j++)M[k][j]/=q;
  for(let i=0;i<n;i++)if(i!==k){const f=M[i][k];for(let j=k;j<=n;j++)M[i][j]-=f*M[k][j];}
 }return M.map(row=>row[n]);
}
// Affine closest point for a subset, with barycentric coordinates.
function affine(ps){
 if(ps.length===1)return [1];const a=ps[0],ds=ps.slice(1).map(p=>sub(p,a));
 const x=solve(ds.map(u=>ds.map(v=>dot(u,v))),ds.map(v=>-dot(v,a)));
 return x&&[1-x.reduce((s,v)=>s+v,0),...x];
}
function closest(simplex){
 let best=null;for(let mask=1;mask<(1<<simplex.length);mask++){
  const ss=simplex.filter((_,i)=>mask&(1<<i));const w=affine(ss.map(x=>x.p));if(!w||w.some(x=>x< -1e-10))continue;
  const weights=w.map(x=>Math.max(0,x)),sum=weights.reduce((s,x)=>s+x,0),p=ss.reduce((s,x,i)=>add(s,mul(x.p,weights[i]/sum)),zero()),d=dot(p,p);
  if(!best||d<best.d)best={ss,p,d};
 }return best;
}
function face(vs,i,j,k){
 const a=vs[i].p,b=vs[j].p,c=vs[k].p,raw=cross(sub(b,a),sub(c,a)),len=norm(raw);if(len<1e-14)return null;
 let n=mul(raw,1/len),d=dot(n,a);if(d<0){[j,k]=[k,j];n=mul(n,-1);d=-d;}return {i,j,k,n,d};
}
function seed(simplex,query){
 const vs=[];const push=v=>{if(!vs.some(x=>norm(sub(x.p,v.p))<1e-11))vs.push(v);};
 simplex.forEach(push);
 for(const x of [-1,0,1])for(const y of [-1,0,1])for(const z of [-1,0,1])if(x||y||z)push(query([x,y,z]));
 // Break directional symmetry at support-face ties. Bounded deterministic
 // tilted axis samples complement the diagonal directions.
 for(let i=0;i<3;i++)for(const sign of [-1,1])for(const j of [1,2])for(const tilt of [-.25,.25]){const d=[0,0,0];d[i]=sign;d[(i+j)%3]=tilt;push(query(d));}
 let best=null,quality=1e-9;
 for(let i=0;i<vs.length-3;i++)for(let j=i+1;j<vs.length-2;j++)for(let k=j+1;k<vs.length-1;k++)for(let l=k+1;l<vs.length;l++){
  const ss=[vs[i],vs[j],vs[k],vs[l]],w=affine(ss.map(x=>x.p));if(!w)continue;const q=Math.min(...w);
  if(q>quality){quality=q;best=ss;if(q>.05)return best;}
 }return best;
}
function epa(vs,query,eps,maxIterations,origin,scale){
 let faces=[[0,1,2],[0,3,1],[0,2,3],[1,3,2]].map(f=>face(vs,...f));
 if(faces.some(x=>!x||x.d<=0))return {status:'indeterminate',reason:'degenerate seed'};
 let lower=0,upper=Infinity;
 for(let iter=1;iter<=maxIterations;iter++){
  faces.sort((a,b)=>a.d-b.d||a.i-b.i||a.j-b.j||a.k-b.k);const f=faces[0],s=query(f.n),u=dot(f.n,s.p);
  lower=f.d;upper=Math.min(upper,u);
  if(u-f.d<=eps){
   // Find a coplanar triangle containing the orthogonal projection.
   for(const g of faces){if(Math.abs(g.d-f.d)>eps||dot(g.n,f.n)<1-1e-8)continue;
    const ss=[vs[g.i],vs[g.j],vs[g.k]],w=affine(ss.map(x=>x.p));if(!w||w.some(x=>x< -1e-8))continue;
    const mix=key=>add(origin,mul(ss.reduce((p,x,i)=>add(p,mul(x[key],w[i])),zero()),scale));
    return {status:'penetrating',normal:f.n.slice(),depthLowerM:lower*scale,depthUpperM:Math.max(lower,upper)*scale,pointA:mix('a'),pointB:mix('b'),epaIterations:iter};
   }
   return {status:'indeterminate',reason:'contact witness',depthLowerM:lower*scale,depthUpperM:Math.max(lower,upper)*scale};
  }
  if(vs.some(x=>norm(sub(x.p,s.p))<1e-11))return {status:'indeterminate',reason:'duplicate EPA support'};
  const visible=faces.filter(g=>dot(g.n,sub(s.p,vs[g.i].p))>1e-12);
  if(!visible.length)return {status:'indeterminate',reason:'EPA visibility'};
  const horizon=new Map();for(const g of visible)for(const [a,b] of [[g.i,g.j],[g.j,g.k],[g.k,g.i]]){const reverse=b+','+a,key=a+','+b;if(horizon.has(reverse))horizon.delete(reverse);else horizon.set(key,[a,b]);}
  const index=vs.length;vs.push(s);faces=faces.filter(g=>!visible.includes(g));for(const [a,b] of horizon.values()){const g=face(vs,a,b,index);if(!g)return {status:'indeterminate',reason:'degenerate EPA horizon'};faces.push(g);}
  if(!horizon.size||faces.length>512)return {status:'indeterminate',reason:'EPA face cap'};
 }
 return {status:'indeterminate',reason:'EPA iteration cap',depthLowerM:lower*scale,depthUpperM:Math.max(lower,upper)*scale};
}
export function convexCollision(first,second,{toleranceM=1e-7,gjkIterations=48,epaIterations=96}={}){
 const a=body(first),b=body(second);req(a.id!==b.id&&num(toleranceM,1e-10,1e-3)&&Number.isInteger(gjkIterations)&&gjkIterations>=1&&gjkIterations<=64&&Number.isInteger(epaIterations)&&epaIterations>=1&&epaIterations<=128,'pair or options');
 const origin=mul(add(a.pos,b.pos),.5),scale=Math.max(a.extent,b.extent,norm(sub(a.pos,b.pos))),eps=Math.max(1e-12,toleranceM/scale);
 const query=d=>{const x=mul(support(a,d,origin),1/scale),y=mul(support(b,mul(d,-1),origin),1/scale);return {p:sub(x,y),a:x,b:y};};
 let d=sub(b.pos,a.pos);if(norm(d)===0)d=axes[0];let simplex=[query(d)];
 for(let i=1;i<=gjkIterations;i++){
  const c=closest(simplex);if(!c)return {status:'indeterminate',reason:'simplex degeneracy',gjkIterations:i};
  if(Math.sqrt(c.d)<=eps){
   const tetra=seed(c.ss,query);if(!tetra)return {status:'indeterminate',reason:'touching or degenerate overlap',gjkIterations:i};
   return {...epa(tetra,query,eps,epaIterations,origin,scale),gjkIterations:i};
  }
  d=mul(c.p,-1);const s=query(d),supportProjection=dot(s.p,unit(d));
  if(supportProjection< -eps)return {status:'separated',separationLowerM:-supportProjection*scale,normal:unit(d),gjkIterations:i};
  if(c.ss.some(x=>norm(sub(x.p,s.p))<1e-12)||c.ss.length>=4)return {status:'indeterminate',reason:'GJK stagnation',gjkIterations:i};
  simplex=[...c.ss,s];
 }
 return {status:'indeterminate',reason:'GJK iteration cap',gjkIterations};
}
export const convexContactPort=Object.freeze({version:1,createShape:createConvexShape,massProperties:convexMassProperties,inertia:convexBodyInertia,collision:convexCollision});
