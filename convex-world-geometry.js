// Polyhedral adapter for the common contact solver. Homogeneous bounded meshes.
import {convexMassProperties} from './convex-contact.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS CONVEX WORLD: '+m)};
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=x=>Math.hypot(...x),unit=x=>mul(x,1/norm(x));
const axes=[[1,0,0],[0,1,0],[0,0,1]],zero=()=>[0,0,0];
const rot=(q,v)=>{const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));};
export const convexData=Symbol('validated convex geometry');
const boxFaces=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[3,7,6],[3,6,2],[0,4,7],[0,7,3],[1,2,6],[1,6,5]];
const boxVertices=h=>[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]].map(v=>v.map((x,i)=>x*h[i]));
function inverse(I){const c=[cross(I[1],I[2]),cross(I[2],I[0]),cross(I[0],I[1])],d=dot(I[0],c[0]);req(d>0&&Number.isFinite(d),'inertia determinant');const J=c.map(row=>mul(row,1/d));req(J.flat().every(Number.isFinite),'inverse inertia');return J;}
function mesh(v,f){
 const normals=f.map(([a,b,c])=>unit(cross(sub(v[b],v[a]),sub(v[c],v[a]))));
 const unique=[];for(const n of normals)if(!unique.some(x=>dot(x,n)>1-1e-12))unique.push(n);
 const edges=new Map();for(let i=0;i<f.length;i++)for(let j=0;j<3;j++){const a=f[i][j],b=f[i][(j+1)%3],k=Math.min(a,b)+','+Math.max(a,b);if(edges.has(k))edges.get(k).faces.push(i);else edges.set(k,{a,b,faces:[i]});}
 const directions=[];for(const e of edges.values()){if(e.faces.length===2&&dot(normals[e.faces[0]],normals[e.faces[1]])>1-1e-12)continue;const d=unit(sub(v[e.b],v[e.a]));if(!directions.some(x=>Math.abs(dot(x,d))>1-1e-12))directions.push(d);}
 return {v,f,normals,unique,directions};
}
export function prepareConvex(b){
 req(b.shape.vertices?.length<=32&&b.shape.triangles?.length<=60,'mesh cap 32 vertices / 60 triangles');
 const m=convexMassProperties(b.shape.vertices,b.shape.triangles,b.massKg),v=m.centredVertices,f=b.shape.triangles.map(x=>x.slice()),g=mesh(v,f),extent=Math.max(...v.map(norm)),size=Math.min(...f.map((t,i)=>dot(g.normals[i],v[t[0]])));
 req(size>=.001&&extent<=100,'minimum centre-to-face distance or extent');
 return {...g,extent,size,inverse:inverse(m.inertiaKgM2),inertia:m.inertiaKgM2,volumeM3:m.volumeM3};
}
export function convexInverseI(b,v){const q=b.orientation,x=rot([q[0],...mul(q.slice(1),-1)],v);return rot(q,b[convexData].inverse.map(row=>dot(row,x)));}
export function convexRadius(b,n){return Math.max(...b[convexData].v.map(v=>Math.abs(dot(n,rot(b.orientation,v)))));}
function poly(b,origin){const g=b[convexData]??mesh(boxVertices(b.shape.halfM),boxFaces);return {...g,v:g.v.map(v=>add(sub(b.positionM,origin),rot(b.orientation,v))),normals:g.normals.map(n=>rot(b.orientation,n)),unique:g.unique.map(n=>rot(b.orientation,n)),directions:g.directions.map(n=>rot(b.orientation,n))};}
function projection(v,n){const p=v.map(x=>dot(x,n));return [Math.min(...p),Math.max(...p)];}
const cross2=(a,b)=>a[0]*b[1]-a[1]*b[0];
function hull(ps,eps){ps=ps.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);const q=[];for(const p of ps)if(!q.some(x=>norm(sub(p,x))<=eps))q.push(p);if(q.length<=2)return q;const part=xs=>{const out=[];for(const p of xs){while(out.length>=2&&cross2(sub(out.at(-1),out.at(-2)),sub(p,out.at(-1)))<=eps**2)out.pop();out.push(p);}return out;};return [...part(q).slice(0,-1),...part(q.slice().reverse()).slice(0,-1)];}
function contains(p,h,eps){if(h.length===1)return norm(sub(p,h[0]))<=eps;if(h.length===2){const d=sub(h[1],h[0]),x=sub(p,h[0]);return Math.abs(cross2(d,x))<=eps*norm(d)&&dot(d,x)>=-eps*norm(d)&&dot(d,x)<=dot(d,d)+eps*norm(d);}return h.every((a,i)=>{const d=sub(h[(i+1)%h.length],a);return cross2(d,sub(p,a))>=-eps*norm(d);});}
function intersect(a,b,eps){const points=[...a.filter(p=>contains(p,b,eps)),...b.filter(p=>contains(p,a,eps))];const edges=h=>h.length===1?[]:h.length===2?[[h[0],h[1]]]:h.map((p,i)=>[p,h[(i+1)%h.length]]);
 for(const [p,q] of edges(a))for(const [r,s] of edges(b)){const u=sub(q,p),v=sub(s,r),w=sub(r,p),d=cross2(u,v);if(Math.abs(d)<=1e-12*norm(u)*norm(v))continue;const t=cross2(w,v)/d,k=cross2(w,u)/d;if(t>=-1e-9&&t<=1+1e-9&&k>=-1e-9&&k<=1+1e-9)points.push(add(p,mul(u,Math.max(0,Math.min(1,t)))));}
 return hull(points,eps);
}
// Clip the incident support face against the reference polygon's side planes.
function clippedFace(A,B,n,ap,eps,origin,charge){
 const alignment=Math.max(...A.normals.map(x=>dot(x,n)));if(alignment<1-1e-10)return [];
 const u=unit(cross(n,axes.reduce((a,b)=>Math.abs(dot(n,a))<Math.abs(dot(n,b))?a:b))),v=cross(n,u);
 const project=p=>[dot(p,u),dot(p,v)];
 const reference=hull(A.v.filter(p=>Math.abs(dot(p,n)-ap)<=eps).map(project),eps);
 if(reference.length<3)return [];
 const k=B.normals.map(x=>dot(x,n)).reduce((best,x,i,all)=>x<all[best]?i:best,0),bn=B.normals[k],bp=dot(B.v[B.f[k][0]],bn);
 const incident=B.v.filter(p=>Math.abs(dot(p,bn)-bp)<=eps);
 const bu=unit(cross(bn,axes.reduce((a,b)=>Math.abs(dot(bn,a))<Math.abs(dot(bn,b))?a:b))),bv=cross(bn,bu);
 const ring=hull(incident.map(p=>[dot(p,bu),dot(p,bv)]),eps);
 let poly=ring.map(p=>add(add(mul(bu,p[0]),mul(bv,p[1])),mul(bn,bp)));
 for(let i=0;i<reference.length;i++){
  const a=reference[i],d=sub(reference[(i+1)%reference.length],a),side=p=>cross2(d,sub(project(p),a)),out=[];
  for(let j=0;j<poly.length;j++){charge(1);const p=poly[j],q=poly[(j+1)%poly.length],x=side(p),y=side(q);if(x>=0)out.push(p);if((x<0&&y>0)||(x>0&&y<0))out.push(add(p,mul(sub(q,p),x/(x-y))));}poly=out;
 }
 const points=[];for(const p of poly){const depth=ap-dot(n,p);if(depth>=-eps){const pointM=add(origin,add(p,mul(n,Math.max(0,depth)*.5)));if(!points.some(c=>norm(sub(c.pointM,pointM))<=eps))points.push({normal:n.slice(),depthM:Math.max(0,depth),pointM,feature:'convex-clipped-face'});}}
 return points;
}
function polyPair(a,b,charge,contacts){
 const origin=a.positionM,A=poly(a,origin),B=poly(b,origin),raw=[...A.unique,...B.unique,...A.directions.flatMap(x=>B.directions.map(y=>cross(x,y)))];let best=null;
 for(const x of raw){const l=norm(x);if(l<1e-10)continue;const n=mul(x,1/l);charge(A.v.length+B.v.length);const [lo,hi]=projection(A.v,n),[l2,h2]=projection(B.v,n),plus=hi-l2,minus=h2-lo;
  const c=plus<=minus?{n,depth:plus,ap:hi,bp:l2}:{n:mul(n,-1),depth:minus,ap:-lo,bp:-h2};
  if(c.depth<0)return {gap:-c.depth,points:[]};if(!best||c.depth<best.depth)best=c;
 }
 req(best,'separating axes');if(!contacts)return {gap:-best.depth,points:[]};
 const {n,depth,ap,bp}=best,eps=1e-8*Math.max(.001,...A.v.map(norm),...B.v.map(norm));
 const u=unit(cross(n,axes.reduce((a,b)=>Math.abs(dot(n,a))<Math.abs(dot(n,b))?a:b))),v=cross(n,u);
 const project=p=>[dot(p,u),dot(p,v)];
 const ha=hull(A.v.filter(p=>Math.abs(dot(p,n)-ap)<=eps).map(project),eps),hb=hull(B.v.filter(p=>Math.abs(dot(p,n)-bp)<=eps).map(project),eps);
 let clipped=clippedFace(A,B,n,ap,eps,origin,charge);if(!clipped.length)clipped=clippedFace(B,A,mul(n,-1),-bp,eps,origin,charge).map(c=>({...c,normal:n.slice()}));if(clipped.length)return {gap:-depth,points:clipped};
 const points=intersect(ha,hb,eps);req(points.length>0,'unresolved support-feature intersection');
 return {gap:-depth,points:points.map(p=>({normal:n.slice(),depthM:depth,pointM:add(origin,add(add(mul(u,p[0]),mul(v,p[1])),mul(n,(ap+bp)/2))),feature:'convex-support-intersection'}))};
}
function closestTriangle(p,a,b,c){
 const n=unit(cross(sub(b,a),sub(c,a))),q=sub(p,mul(n,dot(sub(p,a),n)));
 if([[a,b],[b,c],[c,a]].every(([x,y])=>dot(cross(sub(y,x),sub(q,x)),n)>=-1e-12))return q;
 let best=null,dist=Infinity;for(const [x,y] of [[a,b],[b,c],[c,a]]){const d=sub(y,x),t=Math.max(0,Math.min(1,dot(sub(p,x),d)/dot(d,d))),z=add(x,mul(d,t)),l=norm(sub(p,z));if(l<dist){dist=l;best=z;}}return best;
}
function spherePoly(s,b,charge,contacts){
 const B=poly(b,s.positionM),p=zero(),r=s.shape.radiusM;
 let inside=true,best=null,dist=Infinity;for(let i=0;i<B.f.length;i++){charge(12);const [a,c,d]=B.f[i].map(j=>B.v[j]);if(dot(B.normals[i],mul(a,-1))>0)inside=false;const q=closestTriangle(p,a,c,d),l=norm(q);if(l<dist){dist=l;best={q,n:B.normals[i]};}}
 const gap=inside?-r-dist:dist-r;if(gap>0||!contacts)return {gap,points:[]};
 const n=dist>1e-12?mul(best.q,(inside?-1:1)/dist):mul(best.n,-1);
 return {gap,points:[{normal:n,depthM:-gap,pointM:add(s.positionM,mul(add(mul(n,r),best.q),.5)),feature:'sphere-convex'}]};
}
export function convexPair(a,b,charge,contacts=true){
 if(a.shape.kind==='sphere')return spherePoly(a,b,charge,contacts);
 if(b.shape.kind==='sphere'){const r=spherePoly(b,a,charge,contacts);return {...r,points:r.points.map(c=>({...c,normal:mul(c.normal,-1)}))};}
 return polyPair(a,b,charge,contacts);
}
