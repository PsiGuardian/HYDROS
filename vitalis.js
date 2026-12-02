// VITALIS v1: exact integer micro-points of the existing normalized reserve, NOT joules.
// The only positive external flux is a physically receipted intake. Internal transfers cancel.
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const categories=['activity','physiology','reproduction','death'];
const validBreakdown=(b,n)=>b&&Object.keys(b).length===categories.length&&categories.every(k=>nat(b[k]))&&categories.reduce((s,k)=>s+b[k],0)===n;
const check=(x,m)=>{if(!x)throw Error('HYDROS VITALIS: '+m);};
export const reserveMicro=x=>{check(Number.isFinite(x),'reserve');const n=Math.round(Math.max(0,x)*1e6);check(nat(n),'overflow');return n;};
export const reserveTotal=xs=>xs.reduce((n,x)=>{const a=n+reserveMicro(x.energy);check(nat(a),'total overflow');return a;},0);
export function createReserveLedger(initial){check(nat(initial),'initial');return {version:1,initial,stock:initial,food:0,loss:0,rounding:0,breakdown:Object.fromEntries(categories.map(k=>[k,0])),ticks:0,last:null};}
export function commitReserve(l,{before,after,food,loss,rounding,breakdown}){assertReserveLedger(l);check([before,after,food,loss].every(nat)&&Number.isSafeInteger(rounding)&&validBreakdown(breakdown,loss)&&before===l.stock&&before+food-loss+rounding===after,'unbalanced tick');const n={...l,stock:after,food:l.food+food,loss:l.loss+loss,rounding:l.rounding+rounding,breakdown:Object.fromEntries(categories.map(k=>[k,l.breakdown[k]+breakdown[k]])),ticks:l.ticks+1,last:{before,after,food,loss,rounding,breakdown}};assertReserveLedger(n);Object.assign(l,n);return l;}
export function assertReserveLedger(l){check(l?.version===1&&[l.initial,l.stock,l.food,l.loss,l.ticks].every(nat)&&Number.isSafeInteger(l.rounding)&&validBreakdown(l.breakdown,l.loss)&&l.initial+l.food-l.loss+l.rounding===l.stock,'ledger');if(l.ticks===0)check(l.last===null&&l.initial===l.stock&&l.food===0&&l.loss===0&&l.rounding===0,'initial ledger');else{const r=l.last;check(r&&[r.before,r.after,r.food,r.loss].every(nat)&&Number.isSafeInteger(r.rounding)&&validBreakdown(r.breakdown,r.loss)&&r.after===l.stock&&r.before+r.food-r.loss+r.rounding===r.after,'last tick');}return true;}
export const vitalisPort=Object.freeze({version:1,units:'micro-reserve-point',total:reserveTotal,micro:reserveMicro,create:createReserveLedger,commit:commitReserve,assert:assertReserveLedger});
