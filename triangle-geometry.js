// Shared metric closest-point query on a nondegenerate triangle.
// Caller admits finite coordinates and conditioning. Default preserves legacy convex-world policy.
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=x=>Math.hypot(...x),unit=x=>mul(x,1/norm(x));
export function closestTriangle(p,a,b,c,edgeTolerance=1e-12){
 const n=unit(cross(sub(b,a),sub(c,a))),q=sub(p,mul(n,dot(sub(p,a),n)));
 if([[a,b],[b,c],[c,a]].every(([x,y])=>dot(cross(sub(y,x),sub(q,x)),n)>=-edgeTolerance))return q;
 let best=null,dist=Infinity;for(const [x,y] of [[a,b],[b,c],[c,a]]){const d=sub(y,x),t=Math.max(0,Math.min(1,dot(sub(p,x),d)/dot(d,d))),z=add(x,mul(d,t)),l=norm(sub(p,z));if(l<dist){dist=l;best=z;}}return best;
}
