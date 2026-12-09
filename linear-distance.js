// Shared first-entry primitive for linear Euclidean distance queries.
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k);
const norm=a=>Math.hypot(...a);
// First root of |p+vt|² <= r² on [lo,hi]. Stable near root, no subtraction
// of nearly equal large roots. Scale relative to closest-approach vector.
export function linearRadiusEntry(p,v,r,lo,hi){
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
