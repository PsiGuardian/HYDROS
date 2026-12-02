import test from 'node:test';
import assert from 'node:assert/strict';
import {aetasPort} from '../aetas.js';

function runCases(api,check,throws){
 const {create,step,assert,observe}=api, rules={baseline:3,deficitGain:100,desyncGain:200,reservePerUnit:2,gramsPerUnit:3};
 const s=create(["core","limb"],[10,20]);
 const input={regionIds:["core","limb"],reserve:[1000,3],material:[1000,1000],deficit:[0,1000000],desync:[0,1000000],repairLimit:[1000,1000]};
 const snapshot=JSON.stringify({s,input,rules});
 const out=step(s,input,rules);
 check(JSON.stringify(out.state.damage)==="[0,322]","local damage and limited repair");
 check(JSON.stringify(out.reserve)==="[974,1]","reserve debit");
 check(JSON.stringify(out.material)==="[961,997]","material debit");
 check(JSON.stringify({s,input,rules})===snapshot,"no mutation");
 check(JSON.stringify(out)===JSON.stringify(step(s,input,rules)),"replay");
 check(observe(out.state)[1].integrityPPM===999678,"observation");
 for(const r of out.receipts){check(r.before+r.degraded-r.repaired===r.after,"damage balance");check(r.reserveBefore===r.reserveAfter+r.reserveSpent,"reserve balance");check(r.materialBefore===r.materialAfter+r.materialSpent,"material balance");}
 throws(()=>step(s,{...input,regionIds:["limb","core"]},rules));
 throws(()=>step(s,{...input,material:[NaN,0]},rules));
 throws(()=>step(s,{...input,reserve:Array(2)},rules));
 throws(()=>step(s,input,{...rules,gramsPerUnit:0}));
 throws(()=>create(["core","core"]));
 throws(()=>assert({version:1,regionIds:["core"],damage:[1000001]}));
 const one=create(["core"],[999999]);
 const no={regionIds:["core"],reserve:[0],material:[0],deficit:[1000000],desync:[1000000],repairLimit:[1000000]};
 check(step(one,no,rules).state.damage[0]===1000000,"saturation");
 check(step(create(["core"],[20]),{...no,reserve:[100],material:[0]},rules).receipts[0].repaired===0,"no unfunded repair");
 let state=create(["core"]);
 const steady={...no,reserve:[6],material:[9],deficit:[0],desync:[0]};
 for(let i=0;i<1000;i++){const o=step(state,steady,rules);check(o.state.damage[0]===0,"conditional viable fixed point");state=o.state;}
 // deterministic pseudo-random coverage with safe integer budgets.
 let seed=71;const next=()=>{seed=(seed*48271)%2147483647;return seed;};
 for(let i=0;i<1000;i++){
   const a=create(["r"],[next()%1000001]);
   const p={regionIds:["r"],reserve:[next()%100000001],material:[next()%1000000001],deficit:[next()%1000001],desync:[next()%1000001],repairLimit:[next()%1000001]};
   const o=step(a,p,rules),r=o.receipts[0];
   check(assert(o.state)&&r.before+r.degraded-r.repaired===r.after&&r.reserveBefore===r.reserveAfter+r.reserveSpent&&r.materialBefore===r.materialAfter+r.materialSpent,"random balance");
   check(r.reserveSpent===r.repaired*rules.reservePerUnit&&r.materialSpent===r.repaired*rules.gramsPerUnit,"random cost");
 }
}

test('AETAS: local degradation, funded repair, rejection, replay and balances',()=>runCases(aetasPort,(v,m)=>assert.ok(v,m),fn=>assert.throws(fn,/HYDROS AETAS/)));
