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
 return {left,right,leftHalf:a,rightHalf:b};
}
