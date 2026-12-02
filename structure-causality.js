/** Internal exact local interaction evaluator for STRUCTURE v1. No physical state or inventory is owned here. */
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],scale=(a,s)=>[a[0]*s,a[1]*s,a[2]*s],norm=a=>Math.hypot(a[0],a[1],a[2]);
const check=(x,m)=>{if(!x)throw new RangeError('HYDROS structure: '+m)};
const unit=d=>{const l=norm(d);check(Number.isFinite(l)&&l>1e-12,'degenerate geometry');return {l,n:scale(d,1/l)}};
const same=(a,b)=>Object.is(a[0],b[0])&&Object.is(a[1],b[1])&&Object.is(a[2],b[2]);
const validVec=a=>a.every(Number.isFinite);
export const emptyCausalStats=()=>({evaluations:0,fullEvaluations:0,cacheBuilds:0,localEvaluations:0,possibleInteractions:0,recomputedInteractions:0,reusedInteractions:0,possibleNodes:0,rebuiltNodes:0,possibleDrifts:0,skippedDrifts:0});
export function addCausalStats(a,b){for(const k of Object.keys(a))a[k]+=b[k];return a}
export function exactEqual(a,b){if(Object.is(a,b))return true;if(!a||!b||typeof a!=='object'||typeof b!=='object'||Array.isArray(a)!==Array.isArray(b))return false;const keys=Object.keys(a);return keys.length===Object.keys(b).length&&keys.every(k=>Object.hasOwn(b,k)&&exactEqual(a[k],b[k]));}
export class CausalEvaluator {
 #c;#entries=[];#incidence;#fractureDeps;#nb;#nh;
 constructor(c,bars,hinges){this.#c=c;this.#nb=bars.length;this.#nh=hinges.length;this.#incidence=c.nodes.map(()=>[]);this.#fractureDeps=bars.map(()=>[]);
  const push=(kind,index,p,ids)=>{const e={kind,index,p,ids,slot:this.#entries.length};this.#entries.push(e);ids.forEach((id,j)=>this.#incidence[id].push([e.slot,j]));return e.slot};
  bars.forEach((b,i)=>{const slot=push('bar',i,b,[b.a,b.b]);this.#fractureDeps[i].push(slot)});
  hinges.forEach((h,i)=>{const slot=push('hinge',i,h,[h.a,h.b,h.c]);this.#fractureDeps[h.e1].push(slot);this.#fractureDeps[h.e2].push(slot)});
  c.contactPairs.forEach((p,i)=>push('pair',i,p,[p.a,p.b]));c.planes.forEach((p,i)=>p.nodes.forEach(j=>push('plane',i,p,[j])));
 }
 // Local outputs are immutable by convention, never exposed or serialized. null force means NO addition (important for signed zero).
 #local(e,s){const {p,index,kind}=e,{nodes}=this.#c;let report,forces,ks;
  if(kind==='bar'){
   if(s.brokenAt[index]!==null){report={index,broken:true,brokenAt:s.brokenAt[index],length:norm(sub(s.x[p.b],s.x[p.a])),strain:null,stress:null,force:0,energy:0};forces=[null,null];ks=[null,null]}
   else{const {l,n}=unit(sub(s.x[p.b],s.x[p.a]));check(l>=p.length*1e-4,'bar near collapse');const strain=l/p.length-1,stress=p.young*strain,force=stress*p.area,energy=.5*force*(l-p.length),k=p.young*p.area/p.length*Math.max(1,Math.abs(1-p.length/l));forces=[scale(n,force),scale(n,-force)];ks=[2*k,2*k];report={index,broken:false,brokenAt:null,length:l,strain,stress,force,energy:Math.max(0,energy)}}
  }else if(kind==='hinge'){
   if(s.brokenAt[p.e1]!==null||s.brokenAt[p.e2]!==null){report={index,active:false,angle:null,energy:0};forces=[null,null,null];ks=[null,null,null]}
   else{const a=unit(sub(s.x[p.b],s.x[p.a])),b=unit(sub(s.x[p.c],s.x[p.b])),c=Math.max(-1,Math.min(1,dot(a.n,b.n)));const g1=scale(sub(b.n,scale(a.n,c)),-p.rigidity/a.l),g2=scale(sub(a.n,scale(b.n,c)),-p.rigidity/b.l),k=12*p.rigidity/Math.min(a.l,b.l)**2;forces=[g1,sub(g2,g1),scale(g2,-1)];ks=[k,k,k];report={index,active:true,angle:Math.acos(c),energy:p.rigidity*(1-c)}}
  }else if(kind==='pair'){
   const d=sub(s.x[p.b],s.x[p.a]),l=norm(d),penetration=nodes[p.a].radius+nodes[p.b].radius-l;ks=[2*p.stiffness,2*p.stiffness];report=null;forces=[null,null];if(penetration>0){check(l>.05*(nodes[p.a].radius+nodes[p.b].radius),'excessive contact penetration');const {n}=unit(d),force=p.stiffness*penetration;forces=[scale(n,-force),scale(n,force)];report={kind:'pair',index,a:p.a,b:p.b,penetration,force,energy:.5*force*penetration}}
  }else{const j=e.ids[0],penetration=nodes[j].radius-(dot(s.x[j],p.normal)-p.offset);ks=[p.stiffness];forces=[null];report=null;if(penetration>0){const force=p.stiffness*penetration;forces=[scale(p.normal,force)];report={kind:'plane',index,node:j,penetration,force,energy:.5*force*penetration}}}
  check(forces.every(f=>f===null||validVec(f))&&ks.every(k=>k===null||Number.isFinite(k))&&(!report||Object.values(report).every(v=>typeof v!=='number'||Number.isFinite(v))),'force/energy overflow');return {forces,ks,report};
 }
 evaluate(s,prev,full){const {nodes,gravity}=this.#c,N=nodes.length,E=this.#entries.length,stats=emptyCausalStats();stats.evaluations=1;stats.possibleInteractions=E;stats.possibleNodes=N;
  const meta={x:s.x.slice(),loads:s.loads.slice(),brokenAt:s.brokenAt.slice()}; // arrays of immutable vectors; fracture timestamps copied
  const dirtyNodes=new Set(),dirtyEntries=new Set(),moved=[];
  const dense=()=>{stats.fullEvaluations=1;stats.recomputedInteractions=E;stats.rebuiltNodes=N;return {...full(s),meta,local:null,stats}};
  // Dense changes use the unmodified arithmetic traversal; no approximation. Avoid repeated cache construction in dense regimes.
  if(prev){for(let i=0;i<N;i++){if(!same(s.x[i],prev.meta.x[i]))moved.push(i);if(!same(s.loads[i],prev.meta.loads[i]))dirtyNodes.add(i)}if(moved.length>N*.5)return dense();for(const i of moved)for(const [e] of this.#incidence[i])dirtyEntries.add(e);for(let i=0;i<s.brokenAt.length;i++)if(!Object.is(s.brokenAt[i],prev.meta.brokenAt[i]))for(const e of this.#fractureDeps[i])dirtyEntries.add(e);if(dirtyEntries.size>E*.6)return dense()}
  const build=!prev?.local,local=build?new Array(E):prev.local.slice();if(build){stats.cacheBuilds=1;for(let i=0;i<E;i++)dirtyEntries.add(i);for(let i=0;i<N;i++)dirtyNodes.add(i)}else stats.localEvaluations=1;
  for(const slot of dirtyEntries){const e=this.#entries[slot];local[slot]=this.#local(e,s);for(const id of e.ids)dirtyNodes.add(id)}
  const f=build?new Array(N):prev.f.slice(),external=build?new Array(N):prev.external.slice(),stiffness=build?new Array(N):prev.stiffness.slice();
  // Replay each affected node's additions in precisely the original global ordering. Never subtract old contributions from rounded sums.
  for(const id of dirtyNodes){const ext=add(s.loads[id],scale(gravity,nodes[id].mass));external[id]=ext;const v=ext.slice();let k=0;for(const [slot,j] of this.#incidence[id]){const e=local[slot],force=e.forces[j],stiff=e.ks[j];if(force!==null)for(let d=0;d<3;d++)v[d]+=force[d];if(stiff!==null)k+=stiff}check(validVec(v)&&Number.isFinite(k),'force/energy overflow');f[id]=v;stiffness[id]=k}
  const bars=build?new Array(this.#nb):prev.bars.slice(),hinges=build?new Array(this.#nh):prev.hinges.slice();let contactDirty=build;
  for(const slot of dirtyEntries){const e=this.#entries[slot];if(e.kind==='bar')bars[e.index]=local[slot].report;else if(e.kind==='hinge')hinges[e.index]=local[slot].report;else contactDirty=true}
  const contacts=contactDirty?local.slice(this.#nb+this.#nh).map(e=>e.report).filter(e=>e!==null):prev.contacts;
  stats.recomputedInteractions=dirtyEntries.size;stats.reusedInteractions=E-dirtyEntries.size;stats.rebuiltNodes=dirtyNodes.size;return {f,external,bars,hinges,contacts,stiffness,local,meta,stats};
 }
 graphReport(){return {nodes:this.#c.nodes.length,interactions:this.#entries.length,bars:this.#nb,hinges:this.#nh,contactPairs:this.#c.contactPairs.length,planeParticipants:this.#entries.length-this.#nb-this.#nh-this.#c.contactPairs.length,maxDegree:Math.max(...this.#incidence.map(x=>x.length))};}
}
