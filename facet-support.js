// SUPPORT FACET v1. Read-only static oriented surface observations in SI.
// A geometric candidate is not a contact manifold, force or locomotion admission.
import {buildContactFrame} from './contact.js';
import {closestTriangle} from './triangle-geometry.js';
import {linearSphereTriangleTimeOfImpact,linearCapsuleTriangleTimeOfImpact} from './facet-ccd.js';
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS FACET SUPPORT: '+msg);};
const id=x=>typeof x==='string'&&x.length>0&&x.length<=256;
const scalar=(x,min,max)=>typeof x==='number'&&Number.isFinite(x)&&x>=min&&x<=max;
const vec=x=>Array.isArray(x)&&x.length===3&&x.every(v=>scalar(v,-1e9,1e9));
const sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
const unit=a=>vec(a)&&Math.abs(norm(a)-1)<=1e-10;
const lex=(a,b)=>a<b?-1:a>b?1:0;
const handles=new WeakMap();
function material(r){if(r===null)return null;req(r&&id(r.id)&&Number.isSafeInteger(r.revision)&&r.revision>=0,'material reference');return {id:r.id,revision:r.revision};}
/** An immutable physical observation of a supplied metric surface revision. No construction of shapes or materials. */
export function createFacetSupport({surfaceId,revision,positions,indices,facetIds,materialRefs=null,side='front',maxFacets=8192}={}){
 req(id(surfaceId)&&Number.isSafeInteger(revision)&&revision>=0,'surface identity/revision');
 req(Number.isSafeInteger(maxFacets)&&maxFacets>=1&&maxFacets<=65536,'facet budget');
 req((Array.isArray(positions)||positions instanceof Float64Array)&&positions.length%3===0&&positions.length>=9&&positions.length<=9*maxFacets,'Float64 metric positions');
 req((Array.isArray(indices)||indices instanceof Uint32Array)&&indices.length%3===0&&indices.length>=3&&indices.length<=3*maxFacets,'triangle indices');
 const count=indices.length/3,vertexCount=positions.length/3;
 req(Array.isArray(facetIds)&&facetIds.length===count&&facetIds.every(id)&&new Set(facetIds).size===count,'unique facet IDs');
 req(side==='front'||side==='both','surface sidedness');
 req(materialRefs===null||Array.isArray(materialRefs)&&materialRefs.length===count,'per-facet material references');
 const pts=Array.from({length:vertexCount},(_,i)=>Array.from(positions.slice(i*3,i*3+3)));req(pts.every(vec),'finite local coordinates');
 const faces=new Map();
 for(let i=0;i<count;i++){
  const ids=Array.from(indices.slice(i*3,i*3+3));req(ids.every(j=>Number.isSafeInteger(j)&&j>=0&&j<vertexCount)&&new Set(ids).size===3,'triangle index');
  const [a,b,c]=ids.map(j=>pts[j]),ab=sub(b,a),ac=sub(c,a),length=Math.max(norm(ab),norm(ac),norm(sub(c,b)));req(length>=1e-9,'facet extent');
  const e=mul(ab,1/length),f=mul(ac,1/length),n=cross(e,f),nlen=norm(n);req(nlen>=1e-12,'degenerate or numerically ill-conditioned facet');
  const normal=mul(n,1/nlen),axis=[0,1,2].reduce((i,j)=>Math.abs(normal[j])>Math.abs(normal[i])?j:i,0),u=(axis+1)%3,v=(axis+2)%3,det=e[u]*f[v]-e[v]*f[u];
  faces.set(facetIds[i],{id:facetIds[i],a,b,c,e,f,length,normal,u,v,det,materialRef:material(materialRefs===null?null:materialRefs[i])});
 }
 const h=Object.freeze({version:1,surfaceId,revision,facetCount:count,side});handles.set(h,faces);return h;
}
function hit(f,p,d,maxDistanceM,side,alignment,edgeTolerance){
 let n=f.normal,nd=dot(n,d);if(side==='both'&&nd>0){n=mul(n,-1);nd=-nd;}
 if(-nd<alignment)return null;
 const t=dot(n,sub(f.a,p))/nd;if(!Number.isFinite(t)||t<0||t>maxDistanceM)return null;
 // Use the facet-local scale and dominant normal projection for barycentrics.
 const x=mul(add(sub(p,f.a),mul(d,t)),1/f.length),{u,v,e,f:g,det}=f;
 const b=(x[u]*g[v]-x[v]*g[u])/det,c=(e[u]*x[v]-e[v]*x[u])/det,a=1-b-c;
 if(![a,b,c].every(Number.isFinite)||Math.min(a,b,c)<-edgeTolerance||Math.max(a,b,c)>1+edgeTolerance)return null;
 return {facetId:f.id,distanceM:t===0?0:t,pointM:add(p,mul(d,t)),normal:n.slice(),normalAlignment:-nd,slopeRad:Math.acos(Math.min(1,-nd)),barycentric:[a,b,c],classification:Math.min(a,b,c)<=edgeTolerance?'boundary-candidate':'interior-candidate',materialRef:f.materialRef===null?null:{...f.materialRef}};
}
/** Finite support probes in arbitrary directions. Closest facing layer, all near-equal hits retained. */
export function sampleFacetSupport(handle,{probes,maxTests=262144,edgeTolerance=1e-12,distanceToleranceM=1e-9,minNormalAlignment=1e-8}={}){
 const faces=handles.get(handle);req(faces,'admitted facet support handle');
 req(Array.isArray(probes)&&probes.length<=128&&new Set(probes.map(p=>p?.id)).size===probes.length,'unique probes');
 req(Number.isSafeInteger(maxTests)&&maxTests>=1&&maxTests<=8388608&&scalar(edgeTolerance,0,1e-8)&&scalar(distanceToleranceM,0,1e-3)&&scalar(minNormalAlignment,1e-8,1),'probe policy');
 let tests=0;const observations=[];
 for(const p of probes){req(p&&id(p.id)&&vec(p.originM)&&unit(p.direction)&&scalar(p.maxDistanceM,0,1e9),'finite unit probe');req(p.heading===undefined||unit(p.heading),'unit heading');
  const candidates=p.facetIds??[...faces.keys()];req(Array.isArray(candidates)&&candidates.length<=faces.size&&new Set(candidates).size===candidates.length&&candidates.every(k=>faces.has(k)),'known candidate facet IDs');
  tests+=candidates.length;req(tests<=maxTests,'probe work budget');
  const hits=[];for(const k of candidates){const h=hit(faces.get(k),p.originM,p.direction,p.maxDistanceM,handle.side,minNormalAlignment,edgeTolerance);if(h)hits.push(h);}
  hits.sort((a,b)=>a.distanceM-b.distanceM||lex(a.facetId,b.facetId));
  const nearest=hits.length?hits.filter(h=>h.distanceM-hits[0].distanceM<=distanceToleranceM):[];
  if(p.heading!==undefined)for(const h of nearest){const tangent=sub(p.heading,mul(h.normal,dot(h.normal,p.heading)));h.frame=norm(tangent)>1e-8?buildContactFrame({normal:h.normal,heading:p.heading}):null;}
  observations.push({id:p.id,status:nearest.length?'candidate':'unavailable',hits:nearest,otherHits:hits.length-nearest.length,scope:p.facetIds===undefined?'all-facets':'declared-subset'});
 }
 return {version:1,surfaceId:handle.surfaceId,revision:handle.revision,observations,work:{facetTests:tests},physicalEvaluation:'geometric-candidates-not-force-or-motion-admission'};
}
export const facetSupportPort=Object.freeze({version:1,create:createFacetSupport,sample:sampleFacetSupport});

/** Two-sided sphere sweep of a static surface, independent of probe sidedness.
 * All co-earliest hits (within the declared time tolerance) are returned.
 * Caller subset is not a certificate of global absence of collision. */
export function sweepFacetSupportSphere(handle,{originM,velocityMps,radiusM,durationS,facetIds=null,maxTests=8192,timeToleranceS=1e-9}={}){
 req(vec(originM)&&vec(velocityMps)&&velocityMps.every(x=>Math.abs(x)<=1000)&&scalar(radiusM,1e-6,1e3)&&scalar(durationS,1e-9,10),'sphere sweep bounds');
 req(scalar(timeToleranceS,0,1e-5),'sweep time tolerance');
 const {faces,ids}=selectFacets(handle,facetIds,maxTests);
 const hits=[];for(const k of ids){const f=faces.get(k),o=linearSphereTriangleTimeOfImpact({originM,velocityMps,radiusM,durationS,triangleM:[f.a,f.b,f.c]});if(o.timeS!==null)hits.push({...o,facetId:k,materialRef:f.materialRef===null?null:{...f.materialRef}});}
 hits.sort((a,b)=>a.timeS-b.timeS||lex(a.facetId,b.facetId));
 const first=hits[0]?.timeS??null;
 return {version:1,surfaceId:handle.surfaceId,revision:handle.revision,status:first===null?'clear':first===0?'initial-contact':'impact',timeS:first,hits:first===null?[]:hits.filter(h=>h.timeS-first<=timeToleranceS),scope:facetIds===null?'all-facets':'declared-subset',work:{facetTests:ids.length},numericEvaluation:'Float64-feature-windows-not-certified',physicalEvaluation:'no-force-or-response'};
}

/** Static composite sweep. Any indeterminate facet prevents a global clear/first-impact claim,
 * except a witnessed initial contact. No hidden candidate pruning. */
export function sweepFacetSupportCapsule(handle,{startM,endM,velocityMps,radiusM,durationS,facetIds=null,maxTests=8192,timeToleranceS=1e-9}={}){
 req(vec(startM)&&vec(endM)&&vec(velocityMps)&&velocityMps.every(x=>Math.abs(x)<=1000)&&scalar(radiusM,1e-6,1e3)&&scalar(durationS,1e-9,10),'capsule sweep bounds');
 req(scalar(timeToleranceS,0,1e-5),'sweep time tolerance');
 const {faces,ids}=selectFacets(handle,facetIds,maxTests);
 const hits=[],uncertain=[];
 for(const k of ids){const f=faces.get(k),o=linearCapsuleTriangleTimeOfImpact({startM,endM,velocityMps,radiusM,durationS,triangleM:[f.a,f.b,f.c]});
  if(o.status==='indeterminate')uncertain.push(k);
  else if(o.timeS!==null)hits.push({...o,facetId:k,materialRef:f.materialRef===null?null:{...f.materialRef}});
 }
 hits.sort((a,b)=>a.timeS-b.timeS||lex(a.facetId,b.facetId));
 const first=hits[0]?.timeS??null,indeterminate=uncertain.length>0&&first!==0;
 return {version:1,surfaceId:handle.surfaceId,revision:handle.revision,status:indeterminate?'indeterminate':first===null?'clear':first===0?'initial-contact':'impact',
 timeS:indeterminate?null:first,candidateTimeS:first,uncertainFacetIds:uncertain,
 hits:first===null?[]:hits.filter(h=>h.timeS-first<=timeToleranceS),scope:facetIds===null?'all-facets':'declared-subset',work:{facetTests:ids.length},
 numericEvaluation:'Float64-feature-windows-not-certified',physicalEvaluation:'no-force-or-response'};
}

function selectFacets(handle,facetIds,maxTests){
 const faces=handles.get(handle);req(faces,'admitted facet support handle');
 req(Number.isSafeInteger(maxTests)&&maxTests>=1&&maxTests<=65536,'facet work budget');
 const ids=facetIds===null?[...faces.keys()]:facetIds;
 req(Array.isArray(ids)&&ids.length<=maxTests&&new Set(ids).size===ids.length&&ids.every(k=>faces.has(k)),'known candidate facet IDs and sweep budget');
 return {faces,ids};
}
/** Sphere/static-composite witnesses for an explicitly sampled pose.
 * Two-sided collision, separate facets retained; degenerate normals reported,
 * not resolved by inventing a direction. Not a persistent manifold or solver. */
export function sampleSphereFacetContacts(handle,{centreM,radiusM,facetIds=null,maxTests=8192,contactToleranceM=1e-8}={}){
 req(vec(centreM)&&scalar(radiusM,1e-6,1e3)&&scalar(contactToleranceM,0,1e-5),'sphere contact bounds');
 const {faces,ids}=selectFacets(handle,facetIds,maxTests),contacts=[],ambiguousFacetIds=[];
 for(const id of ids){
  const f=faces.get(id),local=mul(sub(centreM,f.a),1/f.length);
  const localClosest=closestTriangle(local,[0,0,0],f.e,f.f,0),delta=mul(sub(local,localClosest),f.length),distance=norm(delta),gapM=distance-radiusM;
  if(gapM>contactToleranceM)continue;
  if(distance<=Math.max(1e-15,1e-14*f.length)){ambiguousFacetIds.push(id);continue;}
  const normal=mul(delta,1/distance),pointM=add(f.a,mul(localClosest,f.length));
  contacts.push({facetId:id,pointM,normal,gapM,depthM:Math.max(0,-gapM),materialRef:f.materialRef===null?null:{...f.materialRef}});
 }
 contacts.sort((a,b)=>lex(a.facetId,b.facetId));ambiguousFacetIds.sort(lex);
 return {version:1,surfaceId:handle.surfaceId,revision:handle.revision,status:ambiguousFacetIds.length?'indeterminate':contacts.length?'candidate':'clear',contacts,ambiguousFacetIds,scope:facetIds===null?'all-facets':'declared-subset',work:{facetTests:ids.length},physicalEvaluation:'sampled-contact-witnesses-not-manifold-admission'};
}
