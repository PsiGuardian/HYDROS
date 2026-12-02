// FABRICATIO: exact equal-volume diagonal subdivision of an axis-aligned box.
import {convexMassProperties} from './convex-contact.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS FABRICATIO: '+m)};
const sub=(a,b)=>a.map((x,i)=>x-b[i]),dot=(a,b)=>a.reduce((n,x,i)=>n+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export function diagonalPrismPartition(position,half,axes,sign=1){
 req(Array.isArray(axes)&&axes.length===2&&new Set(axes).size===2&&axes.every(x=>[0,1,2].includes(x))&&[1,-1].includes(sign),'diagonal axes');
 const [i,j]=axes,k=[0,1,2].find(x=>x!==i&&x!==j);
 req(position?.length===3&&position.every(Number.isFinite)&&half?.length===3&&half.every(x=>Number.isFinite(x)&&x>0),'diagonal box geometry');
 const build=triangle=>{
  const vertices=[-1,1].flatMap(h=>triangle.map(([u,v])=>{const p=[0,0,0];p[i]=u*half[i];p[j]=v*sign*half[j];p[k]=h*half[k];return p;}));
  const centre=vertices.reduce((a,v)=>a.map((x,j)=>x+v[j]/6),[0,0,0]);
  const triangles=[[0,1,2],[3,4,5],[0,1,4],[0,4,3],[1,2,5],[1,5,4],[2,0,3],[2,3,5]].map(f=>{
   const [a,b,c]=f.map(n=>vertices[n]);return dot(cross(sub(b,a),sub(c,a)),sub(a,centre))>0?f:[f[0],f[2],f[1]];
  });
  const m=convexMassProperties(vertices,triangles),expected=4*half.reduce((n,x)=>n*x,1);
  req(Math.abs(m.volumeM3-expected)<=1e-10*expected,'diagonal volume closure');
  return {shape:{kind:'convex',vertices,triangles},positionM:position.map((x,i)=>x+m.centreOfMassM[i])};
 };
 const fragments=[build([[-1,-1],[1,1],[-1,1]]),build([[-1,-1],[1,-1],[1,1]])];
 const normal=[0,0,0];normal[i]=1/half[i];normal[j]=-sign/half[j];const n=Math.hypot(...normal),unit=normal.map(x=>x/n);
 return {fragments,normal:unit,planeM:dot(unit,position)};
}

// Plane normal and offset are expressed in the body's centre-of-mass frame.
// Clip the existing oriented triangles, then close each side with a cap fan.
const add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a),unit=a=>mul(a,1/norm(a));
function boxMesh(h){
 const vertices=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]].map(v=>v.map((x,i)=>x*h[i]));
 const triangles=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
 return {vertices,triangles};
}
export function planarConvexPartition(position,shape,normalXYZ,offsetM,ratio){
 req(Array.isArray(position)&&position.length===3&&position.every(Number.isFinite)&&Array.isArray(normalXYZ)&&normalXYZ.length===3&&normalXYZ.every(Number.isFinite)&&Number.isFinite(norm(normalXYZ))&&norm(normalXYZ)>0&&Number.isFinite(offsetM),'plane declaration');
 req(ratio&&Number.isSafeInteger(ratio.numerator)&&Number.isSafeInteger(ratio.denominator)&&ratio.numerator>0&&ratio.numerator<ratio.denominator&&ratio.denominator<=1000000,'plane stock ratio');
 const source=shape.kind==='box'?boxMesh(shape.halfM):shape;
 req(['box','convex'].includes(shape.kind),'convex cut source');
 const original=convexMassProperties(source.vertices,source.triangles),vs=original.centredVertices,n=unit(normalXYZ),scale=Math.max(...vs.map(norm)),eps=1e-12*scale;
 const distance=v=>dot(n,v)-offsetM,ds=vs.map(distance);
 req(Math.min(...ds)<-eps&&Math.max(...ds)>eps,'plane must cross interior');
 const snapped=vs.map((v,i)=>Math.abs(ds[i])<=eps?sub(v,mul(n,ds[i])):v),d=ds.map(x=>Math.abs(x)<=eps?0:x);
 function clip(sign){
  const vertices=[],triangles=[],cap=new Set();
  const index=v=>{let i=vertices.findIndex(x=>norm(sub(x,v))<=eps);if(i<0){i=vertices.length;vertices.push(v.slice());}return i;};
  for(const f of source.triangles){
   const poly=[];
   for(let j=0;j<3;j++){
    const a=f[j],b=f[(j+1)%3],da=d[a]*sign,db=d[b]*sign;
    if(da<=0)poly.push(snapped[a]);
    if(da*db<0){const t=d[a]/(d[a]-d[b]);poly.push(add(snapped[a],mul(sub(snapped[b],snapped[a]),t)));}
   }
   const ids=poly.map(index).filter((x,i,a)=>i===0||x!==a[i-1]);if(ids.length>1&&ids[0]===ids.at(-1))ids.pop();
   if(ids.length<3)continue;
   for(const i of ids)if(Math.abs(distance(vertices[i]))<=eps*8)cap.add(i);
   for(let i=1;i<ids.length-1;i++)triangles.push([ids[0],ids[i],ids[i+1]]);
  }
  const boundary=[...cap];req(boundary.length>=3,'closed cap required');
  const centre=mul(boundary.map(i=>vertices[i]).reduce(add,[0,0,0]),1/boundary.length);
  const outward=mul(n,sign),basis=unit(cross(outward,Math.abs(outward[0])<.9?[1,0,0]:[0,1,0])),second=cross(outward,basis);
  const angle=i=>{const v=sub(vertices[i],centre);return Math.atan2(dot(v,second),dot(v,basis));};
  boundary.sort((a,b)=>angle(a)-angle(b));const ci=index(centre);
  for(let i=0;i<boundary.length;i++)triangles.push([ci,boundary[i],boundary[(i+1)%boundary.length]]);
  // Drop indices introduced by zero-area clipped polygons.
  const used=[...new Set(triangles.flat())].sort((a,b)=>a-b),map=new Map(used.map((id,i)=>[id,i]));
  const mesh={kind:'convex',vertices:used.map(i=>vertices[i]),triangles:triangles.map(f=>f.map(i=>map.get(i)))};
  const m=convexMassProperties(mesh.vertices,mesh.triangles);
  return {shape:mesh,positionM:add(position,m.centreOfMassM),volumeM3:m.volumeM3,inertia:m.inertiaKgM2,centre:m.centreOfMassM};
 }
 const fragments=[clip(1),clip(-1)],f=ratio.numerator/ratio.denominator,weights=[f,1-f];
 req(fragments.every((p,i)=>Math.abs(p.volumeM3/original.volumeM3-weights[i])<=1e-9),'geometric volume does not match exact stock ratio');
 const inertia=original.inertiaKgM2.map((row,i)=>row.map((v,j)=>fragments.reduce((sum,p,k)=>sum+weights[k]*(p.inertia[i][j]+(i===j?dot(p.centre,p.centre):0)-p.centre[i]*p.centre[j]),0)-v));
 const inertiaResidualPerKgM2=Math.max(...inertia.flat().map(Math.abs));
 req(inertiaResidualPerKgM2<=1e-9*scale*scale,'parallel-axis inertia closure');
 return {fragments:fragments.map(({shape,positionM,volumeM3})=>({shape,positionM,volumeM3})),normal:n,planeM:dot(n,position)+offsetM,inertiaResidualPerKgM2,cutAreaM2:capArea(fragments[0].shape,n,offsetM,eps)};
}
function capArea(shape,n,offset,eps){
 return shape.triangles.reduce((sum,f)=>{const [a,b,c]=f.map(i=>shape.vertices[i]);return sum+(f.every(i=>Math.abs(dot(n,shape.vertices[i])-offset)<=eps*8)?norm(cross(sub(b,a),sub(c,a)))/2:0);},0);
}
