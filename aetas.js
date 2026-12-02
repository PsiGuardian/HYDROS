// AETAS v1 — normalized regional functional damage, not medical biology.
const SCALE=1000000,MAX_REGIONS=32;
function requireAetas(condition,message){if(!condition)throw new Error("HYDROS AETAS: "+message);}

function integerAetas(n,max=SCALE){return Number.isSafeInteger(n)&&n>=0&&n<=max;}

function idsAetas(ids){requireAetas(Array.isArray(ids)&&ids.length>0&&ids.length<=MAX_REGIONS&&Array.from(ids).every(id=>typeof id==="string"&&id.length>0&&id.length<=128)&&new Set(ids).size===ids.length,"region IDs");}

function assertAetas(s){requireAetas(s?.version===1,"state version");idsAetas(s.regionIds);requireAetas(Array.isArray(s.damage)&&s.damage.length===s.regionIds.length&&Array.from(s.damage).every(n=>integerAetas(n)),"damage");return true;}

function createAetas(regionIds,damage){idsAetas(regionIds);const s={version:1,regionIds:regionIds.slice(),damage:damage===undefined?regionIds.map(()=>0):Array.isArray(damage)?damage.slice():damage};assertAetas(s);return s;}

function vectorAetas(a,n,max,name){requireAetas(Array.isArray(a)&&a.length===n&&Array.from(a).every(x=>integerAetas(x,max)),name);}

function stepAetas(s,input,rules){
 assertAetas(s);const n=s.regionIds.length;
 idsAetas(input?.regionIds);requireAetas(input.regionIds.length===n&&s.regionIds.every((id,i)=>input.regionIds[i]===id),"region identity");
 vectorAetas(input.reserve,n,100000000,"reserve micro-points");
 vectorAetas(input.material,n,1000000000,"repair reagent grams");
 vectorAetas(input.deficit,n,SCALE,"deficit ppm");
 vectorAetas(input.desync,n,SCALE,"desynchronization ppm");
 vectorAetas(input.repairLimit,n,SCALE,"repair limit");
 requireAetas(rules&&["baseline","deficitGain","desyncGain","reservePerUnit","gramsPerUnit"].every(k=>integerAetas(rules[k]))&&rules.reservePerUnit>0&&rules.gramsPerUnit>0,"rules");
 const damage=[],reserve=[],material=[],receipts=[];
 for(let i=0;i<n;i++){
   const before=s.damage[i];
   const requested=rules.baseline+Math.floor(input.deficit[i]*rules.deficitGain/SCALE)+Math.floor(input.desync[i]*rules.desyncGain/SCALE);
   const degraded=Math.min(SCALE-before,requested);
   const repair=Math.min(before+degraded,input.repairLimit[i],Math.floor(input.reserve[i]/rules.reservePerUnit),Math.floor(input.material[i]/rules.gramsPerUnit));
   const reserveSpent=repair*rules.reservePerUnit,materialSpent=repair*rules.gramsPerUnit;
   const after=before+degraded-repair;
   damage.push(after);reserve.push(input.reserve[i]-reserveSpent);material.push(input.material[i]-materialSpent);
   receipts.push({regionId:s.regionIds[i],before,requested,degraded,repaired:repair,after,reserveBefore:input.reserve[i],reserveAfter:reserve[i],reserveSpent,materialBefore:input.material[i],materialAfter:material[i],materialSpent});
 }
 const state=createAetas(s.regionIds,damage);
 return {state,reserve,material,receipts};
}

function observeAetas(s){assertAetas(s);return s.regionIds.map((regionId,i)=>({regionId,damagePPM:s.damage[i],integrityPPM:SCALE-s.damage[i]}));}

export {createAetas,assertAetas,stepAetas,observeAetas};
export const aetasPort=Object.freeze({version:1,create:createAetas,assert:assertAetas,step:stepAetas,observe:observeAetas});
