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
