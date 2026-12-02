// NATURA: continuous human positions across the finite world, localized resource endpoints.
import {observeLandmarks} from './landmarks.js';
import {WORLD_BOUNDS as B,WALK_BOUNDS,riverX,terrainHeight,worldObstacles} from './world-geometry.js';
import {evaluateGroundPath} from './kinematics.js';
const q=v=>Math.round(v*1e9)/1e9;
const ok=(b,msg)=>{if(!b)throw Error('HYDROS NATURA: '+msg);};
export const NATURA_REACH_M=.9;
export const distance=(a,b)=>Math.hypot(a.x-b.x,a.z-b.z);
const obstacles=worldObstacles();
const inWalk=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.z)&&p.x>=WALK_BOUNDS.minX&&p.x<WALK_BOUNDS.maxX&&p.z>=WALK_BOUNDS.minZ&&p.z<WALK_BOUNDS.maxZ;
export function cellAt(g,p){if(!Number.isFinite(p?.x)||!Number.isFinite(p?.z)||p.x<B.minX||p.x>=B.maxX||p.z<B.minZ||p.z>=B.maxZ)return null;return Math.floor((p.z-B.minZ)/(B.maxZ-B.minZ)*g.height)*g.width+Math.floor((p.x-B.minX)/(B.maxX-B.minX)*g.width);}
function free(p,r=.32){return inWalk(p)&&!obstacles.some(o=>p.x>=o.min[0]-r&&p.x<=o.max[0]+r&&p.z>=o.min[2]-r&&p.z<=o.max[2]+r);}
export function center(g,id){ok(Number.isInteger(id)&&id>=0&&id<g.width*g.height,'cell');const dx=(B.maxX-B.minX)/g.width,dz=(B.maxZ-B.minZ)/g.height;for(const [u,v] of [[.5,.5],[.25,.25],[.75,.75],[.25,.75],[.75,.25],[.5,.25],[.5,.75],[.25,.5],[.75,.5]]){const p={x:q(B.minX+(id%g.width+u)*dx),z:q(B.minZ+(Math.floor(id/g.width)+v)*dz)};if(free(p))return p;}return {x:q(B.minX+(id%g.width+.5)*dx),z:q(B.minZ+(Math.floor(id/g.width)+.5)*dz)};}
// Geometry-based endpoints, not discovered by agents until locally observed. A cell may have two banks sharing one stock.
const layoutCache=new Map();
export function layout(g){const key=`${g.width}:${g.height}`;if(layoutCache.has(key))return layoutCache.get(key);const sites=[];for(let row=0;row<g.height;row++){const z=q(B.minZ+(row+.5)*(B.maxZ-B.minZ)/g.height);if(terrainHeight(riverX(z),z)>=-.17)continue;for(const side of [-1,1]){const p={x:q(riverX(z)+side*4.85),z};const cell=cellAt(g,p);if(cell!==null&&free(p))sites.push({id:`water:${row}:${side}`,cell,kind:'water',...p});}}
 for(let cell=0;cell<g.width*g.height;cell++){const p=center(g,cell);if(free(p)&&Math.abs(p.x-riverX(p.z))>5.3)sites.push({id:`food:${cell}`,cell,kind:'food',...p});}const result=Object.freeze(sites.map(Object.freeze));layoutCache.set(key,result);return result;}
export function prepare(cells,g){const sites=layout(g),wet=new Set(sites.filter(s=>s.kind==='water').map(s=>s.cell)),fed=new Set(sites.filter(s=>s.kind==='food').map(s=>s.cell));for(const c of cells){c.materials=wet.has(c.id)?c.materials|8:(c.materials&~8)||1;c.waterCapacity=wet.has(c.id)?c.capacity*2:0;c.water=c.waterCapacity;if(!fed.has(c.id)){c.food=0;c.regen=0;}}}
export function sitesFor(field,g){return layout(g).filter(s=>field.cells[s.cell][s.kind].capacityG>0).map(s=>({...s,availableG:field.cells[s.cell][s.kind].availableG,capacityG:field.cells[s.cell][s.kind].capacityG}));}
export function founder(g,id){const z=q(-16+((id*17)%65)*.5),x=q(riverX(z)+5.7+(id%6)*3.2);const p={x,z};return free(p)?p:center(g,cellAt(g,p));}
// Static sampled paths. Shallow river wading is permitted; swimming is not modelled.
export function path(g,from,to,maxM=1.8,radiusM=.29,heightM=1.75,extra=[]){if(!inWalk(from)||!inWalk(to)||cellAt(g,from)===null||cellAt(g,to)===null||!Number.isFinite(maxM)||maxM<=0||maxM>4||distance(from,to)>maxM+1e-8)return {accepted:false,reason:'boundary or stride length'};const n=Math.max(1,Math.ceil(distance(from,to)/.18)),points=Array.from({length:n+1},(_,i)=>{const x=from.x+(to.x-from.x)*i/n,z=from.z+(to.z-from.z)*i/n;return [x,terrainHeight(x,z),z];});const nearby=obstacles.concat(extra).filter(o=>Math.min(from.x,to.x)-radiusM<=o.max[0]&&Math.max(from.x,to.x)+radiusM>=o.min[0]&&Math.min(from.z,to.z)-radiusM<=o.max[2]&&Math.max(from.z,to.z)+radiusM>=o.min[2]);return evaluateGroundPath({points,radiusM,heightM,maxGrade:.65,maxSegmentM:.35,maxDistanceM:maxM*1.25,bounds:{min:[B.minX,-3,B.minZ],max:[B.maxX,40,B.maxZ]},obstacles:nearby});}
// Navigation lattice is a deterministic static cache, not simulation state. Each edge is checked by HYDROS.
const GRID_STEP=2.5, NX=50,NZ=45;
const node=i=>({x:WALK_BOUNDS.minX+1.25+(i%NX)*GRID_STEP,z:WALK_BOUNDS.minZ+1.25+Math.floor(i/NX)*GRID_STEP});
const gridEdges=new Map();
function edge(g,i,j){const k=i<j?i+':'+j:j+':'+i;if(!gridEdges.has(k))gridEdges.set(k,path(g,node(i),node(j),4).accepted);return gridEdges.get(k);}
function candidates(g,p){const ix=Math.round((p.x-WALK_BOUNDS.minX-1.25)/GRID_STEP),iz=Math.round((p.z-WALK_BOUNDS.minZ-1.25)/GRID_STEP),a=[];for(let dz=-1;dz<=1;dz++)for(let dx=-1;dx<=1;dx++){const x=ix+dx,z=iz+dz;if(x<0||x>=NX||z<0||z>=NZ)continue;const i=z*NX+x,n=node(i),d=distance(p,n);if(d<=3.9&&path(g,p,n,4).accepted)a.push({i,d});}return a.sort((a,b)=>a.d-b.d||a.i-b.i);}
function direct(g,a,b){const n=Math.max(1,Math.ceil(distance(a,b)/2.5));let prev=a;for(let i=1;i<=n;i++){const p={x:a.x+(b.x-a.x)*i/n,z:a.z+(b.z-a.z)*i/n};if(!path(g,prev,p,3).accepted)return false;prev=p;}return true;}
export function route(g,from,to){if(!inWalk(from)||!inWalk(to))return null;if(direct(g,from,to))return [to];const starts=candidates(g,from),ends=new Map(candidates(g,to).map(x=>[x.i,x.d]));if(!starts.length||!ends.size)return null;
 const open=new Map(),best=new Map(),parent=new Map(),closed=new Set();for(const {i,d} of starts){open.set(i,d+distance(node(i),to));best.set(i,d);parent.set(i,null);}
 let goal=null,total=Infinity;while(open.size){let cur=null,score=Infinity;for(const [i,f] of open)if(f<score||f===score&&i<cur){cur=i;score=f;}if(score>=total)break;open.delete(cur);if(closed.has(cur))continue;closed.add(cur);if(ends.has(cur)&&best.get(cur)+ends.get(cur)<total){goal=cur;total=best.get(cur)+ends.get(cur);}const x=cur%NX,z=Math.floor(cur/NX);for(let dz=-1;dz<=1;dz++)for(let dx=-1;dx<=1;dx++){if(!dx&&!dz||x+dx<0||x+dx>=NX||z+dz<0||z+dz>=NZ)continue;const j=(z+dz)*NX+x+dx;if(closed.has(j)||!edge(g,cur,j))continue;const cost=best.get(cur)+Math.hypot(dx,dz)*GRID_STEP;if(cost<(best.get(j)??Infinity)){best.set(j,cost);parent.set(j,cur);open.set(j,cost+distance(node(j),to));}}}
 if(goal===null)return null;const points=[to];for(let i=goal;i!==null;i=parent.get(i))points.push(node(i));points.reverse();return points;
}
export function move(g,from,to,maxM){ok(cellAt(g,from)!==null&&cellAt(g,to)!==null&&Number.isFinite(maxM)&&maxM>0&&maxM<=4,'route');if(distance(from,to)<1e-8)return {...from};const points=route(g,from,to);if(!points)return {...from};let previous=from,remaining=maxM;for(const target of points){const d=distance(previous,target);if(d<1e-8)continue;const f=Math.min(1,remaining/d),p={x:q(previous.x+(target.x-previous.x)*f),z:q(previous.z+(target.z-previous.z)*f)}; // Stop at first waypoint: visual movement follows the same straight segment, not a shortcut.
 if(path(g,from,p,maxM).accepted)return p;return {...from};}return {...from};}
export function access(field,g,position,siteId,kind){const site=sitesFor(field,g).find(s=>s.id===siteId&&s.kind===kind);return !!site&&cellAt(g,position)===site.cell&&distance(position,site)<=NATURA_REACH_M&&path(g,position,site,NATURA_REACH_M).accepted;}
export const naturaPort=Object.freeze({version:1,center,cellAt,sites:sitesFor,prepare,founder,move,path,access,distance,route,landmarks:observeLandmarks});
