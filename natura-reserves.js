// A portable food reserve is a transfer of real mass, not an additional ecological stock.
import {access,cellAt} from './natura.js';
import {takeMetabolicResource} from './metabolism.js';
export const HAND_FOOD_CAPACITY_G=300;
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const idOK=x=>Number.isSafeInteger(x)&&x>0;
const check=(x,m)=>{if(!x)throw Error('HYDROS portable food: '+m);};
export function initializeFoodReserves(field){check(!field.portableFood,'already initialized');field.portableFood={version:1,collectedByCellG:field.cells.map(()=>0),consumedG:0,carried:{},abandoned:[]};}
export function carriedFood(field,id){return field.portableFood.carried[id]??0;}
export function collectFood(field,g,id,position,site,requestedG){check(idOK(id)&&nat(requestedG),'collect parameters');if(!access(field,g,position,site,'food'))return 0;const r=field.portableFood,cell=cellAt(g,position),n=takeMetabolicResource(field,cell,'food',Math.min(requestedG,HAND_FOOD_CAPACITY_G-carriedFood(field,id)));if(n){r.carried[id]=carriedFood(field,id)+n;r.collectedByCellG[cell]+=n;}return n;}
export function eatCarriedFood(field,id,requestedG){check(idOK(id)&&nat(requestedG),'eat parameters');const r=field.portableFood,n=Math.min(carriedFood(field,id),requestedG);if(n){r.carried[id]-=n;r.consumedG+=n;if(!r.carried[id])delete r.carried[id];}return n;}
export function abandonFood(field,g,id,position){check(idOK(id)&&cellAt(g,position)!==null,'abandon parameters');const r=field.portableFood,n=carriedFood(field,id);if(n){r.abandoned.push({owner:id,position:{...position},grams:n});delete r.carried[id];}return n;}
export function assertFoodReserves(field,g,liveIds){const r=field.portableFood;check(r?.version===1&&r.collectedByCellG?.length===field.cells.length&&nat(r.consumedG)&&r.carried&&Array.isArray(r.abandoned),'schema');for(const [i,n] of r.collectedByCellG.entries()){const animal=Object.values(field.biosphere?.cells[i].species??{}).reduce((a,b)=>a+b.foodG,0);check(nat(n)&&n<=field.cells[i].food.spentG-animal,'source debit');}const carried=Object.entries(r.carried);check(carried.every(([id,n])=>idOK(+id)&&String(+id)===id&&liveIds.includes(+id)&&nat(n)&&n>0&&n<=HAND_FOOD_CAPACITY_G),'carrier');check(r.abandoned.every(a=>idOK(a.owner)&&nat(a.grams)&&a.grams>0&&a.grams<=HAND_FOOD_CAPACITY_G&&cellAt(g,a.position)!==null),'abandoned');check(r.collectedByCellG.reduce((a,b)=>a+b,0)===r.consumedG+carried.reduce((a,[,n])=>a+n,0)+r.abandoned.reduce((a,b)=>a+b.grams,0),'mass balance');return true;}
export const portableFoodPort=Object.freeze({version:1,initialize:initializeFoodReserves,carried:carriedFood,collect:collectFood,eat:eatCarriedFood,abandon:abandonFood,assert:assertFoodReserves});
