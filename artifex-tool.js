// ARTIFEX: explicitly reduced uniaxial elastic contact envelope.
// Not a fracture-toughness law, resolved stress field or cutting dynamics.
import {convexWorldManifold} from './rigid-contact.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS ARTIFEX: '+m)};
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),dot=(a,b)=>a.reduce((n,x,i)=>n+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=a=>Math.hypot(...a);
const rotate=(q,v)=>{const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));};
function homogeneous(s,id){
 const x=s.matter.slots.find(x=>x.id===id);
 req(x&&x.kind==='bulk'&&x.porosity===0&&x.grams.every(g=>!g[1]&&!g[2])&&x.grams.filter(g=>g[0]>0).length===1,'homogeneous solid constitutive model required');
 const m=s.matter.materials[x.grams.findIndex(g=>g[0]>0)];
 req(m&&Number.isFinite(m.youngPa)&&m.youngPa>0&&Number.isFinite(m.rupturePa)&&m.rupturePa>0&&m.rupturePa/m.youngPa<=.1,'missing or unsupported uniaxial constitutive data');
 return {ref:m.ref,youngPa:m.youngPa,rupturePa:m.rupturePa};
}
export function toolContactEnvelope(s,{actorId,toolBodyId,bodyId,gripGroup,cutAreaM2,processZoneM}){
 req(s.version===5&&Number.isFinite(cutAreaM2)&&cutAreaM2>0&&Number.isFinite(processZoneM)&&processZoneM>0&&processZoneM<=.001,'explicit reduced process-zone declaration');
 const a=s.matter.actors.find(x=>x.id===actorId),tool=s.mechanics.bodies.find(x=>x.id===toolBodyId),target=s.mechanics.bodies.find(x=>x.id===bodyId);
 const owned=id=>[...s.actorBindings,...s.actorSegments].some(x=>x.actorId===actorId&&x.bodyId===id);
 req(a&&tool&&target&&tool!==target&&s.mappedIds.includes(tool.id)&&s.mappedIds.includes(target.id),'material tool and workpiece');
 const grips=s.mechanics.grips.filter(g=>g.group===gripGroup);
 req(grips.length&&grips.every(g=>g.status==='active'&&g.b===tool.id&&owned(g.a)),'active owned tool grip');
 const pts=convexWorldManifold(tool,target);
 req(pts.length>=3&&pts.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001),'supported face patch required');
 const center=mul(pts.reduce((a,p)=>add(a,p.pointM),[0,0,0]),1/pts.length),normal=pts[0].normal;
 const contactAreaM2=Math.abs(pts.reduce((n,p,i)=>n+dot(cross(sub(p.pointM,center),sub(pts[(i+1)%pts.length].pointM,center)),normal),0))*.5;
 req(Number.isFinite(contactAreaM2)&&contactAreaM2>1e-10,'nondegenerate contact patch required');
 const activeAreaM2=Math.min(contactAreaM2,cutAreaM2),workpiece=homogeneous(s,target.id),instrument=homogeneous(s,tool.id);
 const tractionForceN=workpiece.rupturePa*activeAreaM2,toolForceLimitN=instrument.rupturePa*activeAreaM2;
 const gripForceLimitN=grips.reduce((n,g)=>n+g.maxForceN,0),gripTorqueLimitNm=grips.reduce((n,g)=>n+g.maxTorqueNm,0);
 const leverM=Math.max(...grips.map(g=>norm(sub(center,add(tool.positionM,rotate(tool.orientation,g.anchorBLocalM))))));
 const torqueNm=tractionForceN*leverM;
 const workUJ=Math.ceil(cutAreaM2*processZoneM*workpiece.rupturePa**2/(2*workpiece.youngPa)*1e6);
 req(Number.isSafeInteger(workUJ)&&workUJ>0&&Number.isFinite(torqueNm),'constitutive work estimate overflow');
 const forceLimitN=Math.min(a.forceN,gripForceLimitN,toolForceLimitN),torqueLimitNm=Math.min(a.torqueNm,gripTorqueLimitNm);
 return {model:'uniaxial-elastic-envelope-v1',tool:instrument,workpiece,contactAreaM2,activeAreaM2,cutAreaM2,processZoneM,tractionForceN,toolForceLimitN,gripForceLimitN,forceLimitN,leverM,torqueNm,torqueLimitNm,workUJ,admissible:tractionForceN<=forceLimitN&&torqueNm<=torqueLimitNm,limitations:'uniform traction and elastic process-zone estimate; no measured cutting force, fracture energy, wear or stress distribution'};
}

// Reduced contact-area bound for a passive material connector. These are
// admission ceilings, not computed failure criteria or a resolved stress field.
export function connectorContactEnvelope(s,aId,bId){
 const a=s.mechanics.bodies.find(b=>b.id===aId),b=s.mechanics.bodies.find(b=>b.id===bId);
 req(a&&b&&a!==b&&s.mappedIds.includes(a.id)&&s.mappedIds.includes(b.id),'material connector endpoints');
 const pts=convexWorldManifold(a,b);
 req(pts.length>=3&&pts.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001),'supported connector face required');
 const centre=mul(pts.reduce((a,p)=>add(a,p.pointM),[0,0,0]),1/pts.length),normal=pts[0].normal;
 const contactAreaM2=Math.abs(pts.reduce((n,p,i)=>n+dot(cross(sub(p.pointM,centre),sub(pts[(i+1)%pts.length].pointM,centre)),normal),0))*.5;
 req(Number.isFinite(contactAreaM2)&&contactAreaM2>1e-10,'nondegenerate connector face required');
 const materials=[homogeneous(s,aId),homogeneous(s,bId)],stressPa=Math.min(...materials.map(m=>m.rupturePa));
 const radiusM=Math.max(...pts.map(p=>norm(sub(p.pointM,centre)))),forceCeilingN=stressPa*contactAreaM2,torqueCeilingNm=forceCeilingN*radiusM;
 req(Number.isFinite(forceCeilingN)&&Number.isFinite(torqueCeilingNm),'connector envelope overflow');
 return {model:'uniform-traction-ceiling-v1',materials,contactAreaM2,centreM:centre,stressPa,radiusM,forceCeilingN,torqueCeilingNm,limitations:'upper admission scales for uniform traction on actual face; not guaranteed connector strength or fatigue life'};
}
