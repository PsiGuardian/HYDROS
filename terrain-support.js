// Read-only native geometry for finite box top faces, ramps and raised steps.
import {mixedRigidProjection,convexWorldManifold} from './rigid-contact.js';
import {createConvexHybridWorld} from './hybrid-world.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS TERRAIN SUPPORT: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const v=x=>Array.isArray(x)&&x.length===3&&x.every(n=>num(n,-1e6,1e6));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const copy=x=>JSON.parse(JSON.stringify(x));
function rot(q,v){const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));}
function surfaces(state,ids){
 const world=createConvexHybridWorld(state);req(Array.isArray(ids)&&ids.length>0&&ids.length<=128&&new Set(ids).size===ids.length,'support IDs');
 return {world,faces:ids.map(id=>{const b=world.bodies.find(b=>b.id===id);req(b?.fixed&&b.shape.kind==='box','fixed box support required');const [u,n,w]=[[1,0,0],[0,1,0],[0,0,1]].map(a=>rot(b.orientation,a));req(n[1]>=.1,'upward top face required');const p=add(b.positionM,mul(n,b.shape.halfM[1]));return {body:b,u,n,w,p,plane:dot(n,p),slopeRad:Math.acos(Math.max(-1,Math.min(1,n[1])))};})};
}
function at(f,x,z,ceiling){
 const y=(f.plane-f.n[0]*x-f.n[2]*z)/f.n[1],p=[x,y,z],d=sub(p,f.p),h=f.body.shape.halfM;
 if(y>ceiling||Math.abs(dot(d,f.u))>h[0]+1e-10||Math.abs(dot(d,f.w))>h[2]+1e-10)return null;
 return {supportId:f.body.id,heightM:y,pointM:p,normal:f.n.slice(),slopeRad:f.slopeRad};
}
export function sampleTerrainSupport(state,{supportIds,probes}){
 const {faces}=surfaces(state,supportIds);req(Array.isArray(probes)&&probes.length<=128&&new Set(probes.map(p=>p.id)).size===probes.length,'probes');
 return copy(probes.map(p=>{req(typeof p.id==='string'&&p.id.length>0&&p.id.length<=96&&num(p.xM,-1e6,1e6)&&num(p.zM,-1e6,1e6)&&num(p.ceilingM,-1e6,1e6),'probe');const hits=faces.map(f=>at(f,p.xM,p.zM,p.ceilingM)).filter(Boolean).sort((a,b)=>b.heightM-a.heightM||(a.supportId<b.supportId?-1:1));return {id:p.id,status:hits.length?'top-face':'unavailable',surface:hits[0]??null};}));
}
export function observeFootTerrain(state,{supportIds,footId}){
 const {world,faces}=surfaces(state,supportIds),b=world.bodies.find(b=>b.id===footId);req(b&&!b.fixed,'mobile foot');
 return copy(faces.map(f=>{
  const a=mixedRigidProjection(b,f.u),c=mixedRigidProjection(b,f.w),u=dot(f.u,f.p),w=dot(f.w,f.p),h=f.body.shape.halfM;
  const contained=a.minM>=u-h[0]&&a.maxM<=u+h[0]&&c.minM>=w-h[2]&&c.maxM<=w+h[2];
  const overlaps=a.maxM>=u-h[0]&&a.minM<=u+h[0]&&c.maxM>=w-h[2]&&c.minM<=w+h[2];
  const normalClearanceM=mixedRigidProjection(b,f.n).minM-f.plane;
  const contacts=convexWorldManifold(f.body,b).filter(p=>dot(p.normal,f.n)>.99);
  return {supportId:f.body.id,normal:f.n,slopeRad:f.slopeRad,footprintStatus:contained?'contained':overlaps?'partial-or-overlap':'outside',normalClearanceM:contained?normalClearanceM:null,topContacts:contacts,model:'finite-top-face-not-contact-force'};
 }));
}
export function terrainStepCandidate(state,{supportIds,fromM,toM,ceilingM,maxRiseM,maxDropM,maxSlopeRad,clearanceM}){
 req(v(fromM)&&v(toM)&&num(ceilingM,-1e6,1e6)&&num(maxRiseM,0,100)&&num(maxDropM,0,100)&&num(maxSlopeRad,0,Math.PI/2)&&num(clearanceM,0,100),'step candidate');
 const [a,b]=sampleTerrainSupport(state,{supportIds,probes:[{id:'from',xM:fromM[0],zM:fromM[2],ceilingM},{id:'to',xM:toM[0],zM:toM[2],ceilingM}]});
 if(!a.surface||!b.surface)return {status:'unavailable',reason:'missing-top-face',from:a,to:b};
 const rise=b.surface.heightM-a.surface.heightM,allowed=rise<=maxRiseM&&rise>=-maxDropM&&b.surface.slopeRad<=maxSlopeRad;
 return {status:allowed?'candidate':'refused',reason:allowed?null:'terrain-envelope',riseM:rise,targetTopM:b.surface.heightM,endpointClearanceTargetM:Math.max(a.surface.heightM,b.surface.heightM)+clearanceM,from:a,to:b,model:'endpoint-geometry-only-not-path-clearance-or-admitted-action'};
}
export const terrainSupportPort=Object.freeze({version:1,sample:sampleTerrainSupport,foot:observeFootTerrain,candidate:terrainStepCandidate});
