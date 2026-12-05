// HYDROS: preliminary longitudinal grading and signed earthwork volumes in SI units.
// Sampled straight strip, no soil mechanics, construction or support admission.
const requireValue=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS earthwork: '+msg);};
const finite=x=>Number.isFinite(x)&&Math.abs(x)<=1e6;
const ordered=a=>Array.isArray(a)&&a.length>=2&&a.every((x,i)=>finite(x)&&(i===0||x>a[i-1]));
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
export function designGrade({stations,natural,maxGrade,start=natural?.[0],end=natural?.at(-1)}={}){
 requireValue(ordered(stations)&&stations.length<=4096&&Array.isArray(natural)&&natural.length===stations.length&&natural.every(finite)&&finite(start)&&finite(end)&&finite(maxGrade)&&maxGrade>=0&&maxGrade<=1,'profile');
 const span=stations.at(-1)-stations[0];
 if(Math.abs(end-start)>maxGrade*span)return {accepted:false,reason:'endpoint-grade'};
 const grade=[start];
 for(let i=1;i<stations.length-1;i++){
  const ds=stations[i]-stations[i-1],remaining=stations.at(-1)-stations[i],lo=Math.max(grade[i-1]-maxGrade*ds,end-maxGrade*remaining),hi=Math.min(grade[i-1]+maxGrade*ds,end+maxGrade*remaining);
  grade.push(clamp(natural[i],lo,hi));
 }
 grade.push(end);return {accepted:true,grade};
}
// Integrate positive part of a linear scalar over a triangle of known area.
// One positive vertex gives a similar triangle; two use the signed integral
// plus the negative corner. No cancellation of cut against fill within a cell.
function positiveVolume(a,b,c,area){
 const v=[a,b,c].sort((x,y)=>x-y),[lo,mid,hi]=v;
 if(hi<=0)return 0;if(lo>=0)return area*(lo+mid+hi)/3;
 if(mid<=0)return area*hi/3*(hi/(hi-lo))*(hi/(hi-mid));
 return area*(lo+mid+hi)/3+area*(-lo)/3*((-lo)/(mid-lo))*((-lo)/(hi-lo));
}
export function estimateEarthwork({stations,offsets,terrain,grade}={}){
 requireValue(ordered(stations)&&ordered(offsets)&&stations.length<=4096&&offsets.length<=129&&stations.length*offsets.length<=200000&&Array.isArray(terrain)&&terrain.length===stations.length&&terrain.every(r=>Array.isArray(r)&&r.length===offsets.length&&r.every(finite))&&Array.isArray(grade)&&grade.length===stations.length&&grade.every(finite),'strip samples');
 let cutM3=0,fillM3=0,maxCutM=0,maxFillM=0,maxLongitudinalGrade=0;
 let prev=null;
 for(let i=0;i<stations.length;i++){
  const row=terrain[i].map(h=>grade[i]-h);
  for(const d of row){maxCutM=Math.max(maxCutM,-d);maxFillM=Math.max(maxFillM,d);}
  if(prev){const ds=stations[i]-stations[i-1];maxLongitudinalGrade=Math.max(maxLongitudinalGrade,Math.abs(grade[i]-grade[i-1])/ds);
   for(let j=1;j<offsets.length;j++){
    const area=ds*(offsets[j]-offsets[j-1])/2,a=prev[j-1],b=prev[j],c=row[j-1],d=row[j];
    fillM3+=positiveVolume(a,b,c,area)+positiveVolume(d,c,b,area);
    cutM3+=positiveVolume(-a,-b,-c,area)+positiveVolume(-d,-c,-b,area);
   }
  }prev=row;
 }
 return {cutM3,fillM3,netImportM3:fillM3-cutM3,maxCutM,maxFillM,maxLongitudinalGrade,areaM2:(stations.at(-1)-stations[0])*(offsets.at(-1)-offsets[0]),model:'piecewise linear sampled strip; geometric volumes only'};
}

// Preliminary dry-soil mass budget. No material transfer or compaction command.
export function budgetEarthworkMass({cutM3,fillM3,cutDryDensityKgM3,fillDryDensityKgM3,recoveryFraction,availableStockKg=0}={}){
 const nonnegative=x=>finite(x)&&x>=0;
 requireValue([cutM3,fillM3,availableStockKg].every(x=>Number.isFinite(x)&&x>=0&&x<=1e12)&&nonnegative(cutDryDensityKgM3)&&cutDryDensityKgM3>0&&nonnegative(fillDryDensityKgM3)&&fillDryDensityKgM3>0&&Number.isFinite(recoveryFraction)&&recoveryFraction>=0&&recoveryFraction<=1,'dry mass budget');
 const excavatedKg=cutM3*cutDryDensityKgM3,requiredKg=fillM3*fillDryDensityKgM3,reusableKg=excavatedKg*recoveryFraction,rejectedKg=excavatedKg-reusableKg;
 const reusedKg=Math.min(reusableKg,requiredKg),stockUsedKg=Math.min(availableStockKg,requiredKg-reusedKg),importKg=requiredKg-reusedKg-stockUsedKg;
 return {excavatedKg,requiredKg,reusableKg,rejectedKg,reusedKg,stockUsedKg,importKg,remainingStockKg:availableStockKg-stockUsedKg,surplusKg:reusableKg-reusedKg,model:'dry mass design budget; no actual transfer'};
}
