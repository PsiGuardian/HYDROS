// DIFFERENTIATIO A: exact rational extensive partition, never round material.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS DIFFERENTIATIO: '+m)};
export function partitionFraction(r){
 req(r&&typeof r==='object'&&!Array.isArray(r)&&Object.keys(r).length===2&&Number.isSafeInteger(r.numerator)&&Number.isSafeInteger(r.denominator)&&r.denominator<=1000000&&r.numerator>0&&r.numerator<r.denominator,'invalid partition ratio');
 return r.numerator/r.denominator;
}
export function partitionInteger(n,r){
 partitionFraction(r);
 req(Number.isSafeInteger(n)&&n>=0,'invalid extensive integer');
 const p=BigInt(n)*BigInt(r.numerator),d=BigInt(r.denominator);
 req(p%d===0n,'nonintegral homogeneous partition');
 const a=Number(p/d);return [a,n-a];
}
export function partitionStock(grams,r){
 const pairs=grams.map(g=>g.map(n=>partitionInteger(n,r)));
 return [0,1].map(i=>pairs.map(g=>g.map(p=>p[i])));
}
export function partitionBox(position,half,axis,r){
 const f=partitionFraction(r);
 req([0,1,2].includes(axis)&&Array.isArray(position)&&position.length===3&&position.every(Number.isFinite)&&Array.isArray(half)&&half.length===3&&half.every(x=>Number.isFinite(x)&&x>0),'box geometry');
 const a=half.slice(),b=half.slice();a[axis]*=f;b[axis]-=a[axis];
 const left=position.slice(),right=position.slice();left[axis]-=b[axis];right[axis]+=a[axis];
 // SAT requires a nonpositive separation, not a numerically positive gap.
 // Correct only an outward floating-point rounding error, by at most a few
 // ulps; the native first-moment, penetration and energy audits still apply.
 const span=a[axis]+b[axis],gap=right[axis]-left[axis]-span;
 if(gap>0){
  const correction=Math.max(gap,Number.EPSILON*Math.max(Math.abs(left[axis]),Math.abs(right[axis]),span));
  req(correction<=1e-10,'partition seam precision');
  right[axis]-=correction;
  if(right[axis]-left[axis]>span)left[axis]+=correction;
  req(right[axis]-left[axis]<=span&&span-(right[axis]-left[axis])<=1e-10,'partition seam closure');
 }
 return {left,right,leftHalf:a,rightHalf:b};
}

// Immutable declaration-derived regional migration. Exact homogeneous
// extensive histories are required; nonintegral histories are rejected.
export const regionalPartitionRatio=q=>q.partitionRatio??{numerator:1,denominator:2};
export function partitionRegionalRecord(record,q,fields){
 const ratio=regionalPartitionRatio(q),a={...record},b={...record,bodyId:q.newBodyId};
 for(const k of fields){const [x,y]=partitionInteger(record[k],ratio);a[k]=x;b[k]=y;}
 return [a,b];
}
export function mergeRegionalRecords(a,b,fields){
 const out={...a};
 for(const k of fields){
  req(Number.isSafeInteger(a[k])&&a[k]>=0&&Number.isSafeInteger(b[k])&&b[k]>=0&&Number.isSafeInteger(a[k]+b[k]),'regional history overflow');
  out[k]=a[k]+b[k];
 }
 return out;
}
// Split cumulative integer demand, not independently rounded regional clocks.
export function partitionCumulative(n,r){
 partitionFraction(r);req(Number.isSafeInteger(n)&&n>=0,'invalid cumulative demand');
 const left=Number(BigInt(n)*BigInt(r.numerator)/BigInt(r.denominator));
 return [left,n-left];
}
