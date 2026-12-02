// Shared native sampling clock for coordinated pump foci.
export function pumpFocusDeclarations(p){
 return [{edgeId:p.edgeId,headPa:p.headPa,phaseOffsetSamples:0},...(p.additionalFoci??[])];
}
export function pumpFocusPhase(p,f,samples){
 const period=p.contractSamples+p.relaxSamples,phaseIndex=(samples+f.phaseOffsetSamples)%period;
 return {...f,phaseIndex,phase:phaseIndex<p.contractSamples?'contraction':'relaxation'};
}
export function pumpContractionCount(p,f,samples){
 const period=p.contractSamples+p.relaxSamples;
 let count=Math.floor(samples/period)*p.contractSamples;
 for(let i=0;i<samples%period;i++)count+=Number((i+f.phaseOffsetSamples)%period<p.contractSamples);
 return count;
}
export function stronglyConnected(ids,edges){
 if(!ids.length)return false;
 const reach=reverse=>{
  const seen=new Set([ids[0]]);
  for(let i=0;i<ids.length;i++)for(const e of edges){const a=reverse?e.b:e.a,b=reverse?e.a:e.b;if(seen.has(a))seen.add(b);}
  return seen.size===ids.length;
 };
 return reach(false)&&reach(true);
}
