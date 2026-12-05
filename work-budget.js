// Shared integer microjoule account used by reduced native physical domains.
export const MAX_WORK_UJ=1e15;
const nat=x=>Number.isSafeInteger(x)&&x>=0&&x<=MAX_WORK_UJ;
export function validWorkBudget(a){return !!a&&nat(a.initialWorkUJ)&&nat(a.workUJ)&&nat(a.spentUJ)&&a.workUJ+a.spentUJ===a.initialWorkUJ;}
export function debitWorkBudget(a,n){if(!validWorkBudget(a)||!nat(n)||n>a.workUJ)return false;a.workUJ-=n;a.spentUJ+=n;return true;}

// Admission of a resolved source interval; caller supplies a private account.
export function admitSourceWork(budget,motorWorkJ,dt,maxMotorPowerW){
 const refuse=reason=>({accepted:false,reason}); let sourceWorkUJ=0,roundingUJ=0;
 if(budget){if(motorWorkJ<0)return refuse('reverse-source-work');if(motorWorkJ/dt>maxMotorPowerW)return refuse('motor-power');sourceWorkUJ=Math.ceil(motorWorkJ*1e6);if(!debitWorkBudget(budget,sourceWorkUJ))return refuse('insufficient-work');roundingUJ=sourceWorkUJ-motorWorkJ*1e6;}
 return {accepted:true,sourceWorkUJ,roundingUJ};
}
