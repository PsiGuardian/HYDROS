// Shared integer microjoule account used by reduced native physical domains.
export const MAX_WORK_UJ=1e15;
const nat=x=>Number.isSafeInteger(x)&&x>=0&&x<=MAX_WORK_UJ;
export function validWorkBudget(a){return !!a&&nat(a.initialWorkUJ)&&nat(a.workUJ)&&nat(a.spentUJ)&&a.workUJ+a.spentUJ===a.initialWorkUJ;}
export function debitWorkBudget(a,n){if(!validWorkBudget(a)||!nat(n)||n>a.workUJ)return false;a.workUJ-=n;a.spentUJ+=n;return true;}
