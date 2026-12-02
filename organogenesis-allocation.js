// Exact capped largest-remainder allocation across native functional deficits.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS FUNCTIONAL ALLOCATION: '+m)};
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const order=(a,b)=>a<b?-1:a>b?1:0;
export function allocateDeficits(rows,budget){
 req(nat(budget)&&Array.isArray(rows)&&rows.length<=32&&new Set(rows.map(r=>r.bodyId)).size===rows.length&&rows.every(r=>typeof r.bodyId==='string'&&nat(r.deficitUJ)),'allocation inputs');
 const total=rows.reduce((n,r)=>n+BigInt(r.deficitUJ),0n),available=BigInt(budget),amount=available<total?available:total;
 const shares=rows.map(r=>{
  const product=BigInt(r.deficitUJ)*amount;
  return {bodyId:r.bodyId,deficitUJ:r.deficitUJ,allocatedUJ:total?Number(product/total):0,remainder:total?product%total:0n};
 });
 let left=Number(amount)-shares.reduce((n,r)=>n+r.allocatedUJ,0);
 for(const r of shares.slice().sort((a,b)=>a.remainder===b.remainder?order(a.bodyId,b.bodyId):a.remainder>b.remainder?-1:1)){
  if(!left)break;
  if(r.allocatedUJ<r.deficitUJ){r.allocatedUJ++;left--;}
 }
 req(left===0&&shares.every(r=>r.allocatedUJ<=r.deficitUJ),'allocation closure');
 return {allocatedUJ:Number(amount),shares:shares.map(({remainder,...r})=>r)};
}
