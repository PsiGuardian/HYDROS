// OPTIMUM: bounded sequential cycle trials; observational response cross-moments.
const finite=Number.isFinite,integer=(x,l,h)=>Number.isSafeInteger(x)&&x>=l&&x<=h;
const cap=(x,l,h)=>Math.max(l,Math.min(h,x)),zero=()=>Array.from({length:4},()=>[0,0,0,0]);
export function validateOptimum(s,q){
 return s&&integer(s.active,0,q.scales.length-1)&&integer(s.startStep,0,1e9)&&finite(s.forwardM)&&integer(s.workUJ,0,1e15)&&finite(s.peakDrift)&&s.peakDrift>=0&&typeof s.unsafe==='boolean'&&integer(s.cycles,0,1e9)&&s.history?.length===q.scales.length&&s.history.every(r=>integer(r.good,0,1e9)&&integer(r.bad,0,1e9)&&finite(r.costSum)&&r.costSum>=0)&&s.cross?.length===4&&s.cross.every(row=>row.length===4&&row.every(finite))&&integer(s.observations,0,1e9)&&(s.previous===null||typeof s.previous.phase==='string'&&s.previous.tracks?.length===4&&s.previous.tracks.every(t=>finite(t.rate)&&finite(t.effort)&&Math.abs(t.effort)<=1+1e-9));
}
export function optimumStep(old,q,x){
 const s=old?structuredClone(old):{active:0,startStep:0,forwardM:0,workUJ:0,peakDrift:0,unsafe:false,cycles:0,history:q.scales.map(()=>({good:0,bad:0,costSum:0})),cross:zero(),observations:0,previous:null};
 // Rate changes correlated with earlier normalized efforts, not a causal Jacobian.
 if(!x.unsafe&&s.previous?.phase===x.phase){
  s.observations=Math.min(1e9,s.observations+1);
  for(let i=0;i<4;i++)for(let j=0;j<4;j++){
   const v=cap((x.tracks[i].rate-s.previous.tracks[i].rate)*s.previous.tracks[j].effort,-1e4,1e4);
   s.cross[i][j]+=(v-s.cross[i][j])/s.observations;
  }
 }
 s.previous=x.unsafe?null:{phase:x.phase,tracks:x.tracks.map(t=>({...t}))};
 s.forwardM+=x.forwardM;s.workUJ+=x.workUJ;s.peakDrift=Math.max(s.peakDrift,x.driftFraction);s.unsafe||=x.unsafe;
 // A full bilateral cycle is exactly two completed steps. Never rewind mechanics.
 if(x.completed-s.startStep<2)return s;
 const r=s.history[s.active],good=!s.unsafe&&s.peakDrift<=q.maxDriftFraction&&s.forwardM>=q.minForwardM;
 if(good){r.good++;r.costSum+=s.workUJ/1e6/s.forwardM+q.driftWeight*s.peakDrift*s.peakDrift;}else r.bad++;
 s.cycles++;
 const best=()=>s.history.map((r,i)=>({i,score:r.good&&r.bad===0?r.costSum/r.good:Infinity})).sort((a,b)=>a.score-b.score||a.i-b.i)[0];
 // Failed candidates are not retried. Exploration only after a safe cycle.
 const trial=good?s.history.findIndex(r=>r.bad===0&&r.good<q.trialsPerCandidate):-1;
 const b=best();s.active=trial>=0?trial:Number.isFinite(b.score)?b.i:0;
 s.startStep=x.completed;s.forwardM=0;s.workUJ=0;s.peakDrift=0;s.unsafe=false;s.previous=null;
 return s;
}
