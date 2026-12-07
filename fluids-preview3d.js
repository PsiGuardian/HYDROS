import {PeriodicPressurePlan3D} from './fluids-fft.js';
import {solveGraphPressure,createOrbitPressureSolver,pressureAt,expandPressure,applyCompactPressure} from './fluids-pressure-iterative.js';
/** Experimental 3D incompressible MAC grid, periodic box, fixed voxel obstacles.
 * First-order upwind transport, approximate cross-face interpolation, projected
 * velocity, optional constant eddy viscosity. No production energy certificate.
 */
export const FLUIDS_PREVIEW_3D_STATUS=Object.freeze({status:'experimental',dimension:3,freeSurface:'passive-marker-only',solids:'fixed-voxel-no-through-flow',coupling:'not-implemented',compressibility:'not-implemented',turbulence:'constant-eddy-viscosity-only',refinement:'bounded-global-substeps-only',reduction:'exact-uniform-domain-rest-and-local-stencil'});
const fail=message=>{throw new RangeError('HYDROS 3D preview: '+message)};
const number=(v,min,max)=>{if(!Number.isFinite(v)||v<min||v>max)fail('invalid numeric input');return v};
const field=(v,n,min=-1e6,max=1e6)=>{if(v==null)return new Float64Array(n);if(v.length!==n)fail('field shape');return Float64Array.from(v,x=>number(x,min,max))};
// Only an exactly constant field is admitted. Missing fields are implicit zero.
// A non-uniform field is validated by the existing dense constructor instead.
const constant=(v,n,min=-1e6,max=1e6)=>{
 if(v==null)return 0;if(v.length!==n)fail('field shape');
 const first=number(v[0],min,max);
 for(let k=1;k<n;k++)if(!Object.is(v[k],first))return null;
 return first;
};
export class HydrosFluidsPreview3D {
 #n;#size;#h;#nu;#density;#next;#prev;#fluid;#open;#u;#marker;#time=0;#a;#pressure;#constant;#reduction;#restVolume=null;#compactMarkerVolume=0;#work=null;#blocks=null;#localReduction=false;#hasSolids=false;#zeroMarker=false;#pressurePlan=null;#spectralEligible=false;#pressureReuse;#pressureOrbitReduction;#orbitSolver;#pressureCompact;
 constructor({size=12,length=1,density=1000,viscosity=.000001,eddyViscosity=0,solid,u,v,w,marker,acceleration=[0,0,0],uniformReduction=true,blockReduction=uniformReduction,pressureSolver='auto',pressureReuse=true,pressureOrbitReduction=true,pressureCompact=false}={}){
  if(!Number.isInteger(size)||size<4||size>32)fail('size 4..32');this.#size=size;this.#n=size**3;this.#h=number(length,.01,1e4)/size;this.#density=number(density,1e-6,1e6);this.#nu=number(viscosity,0,10)+number(eddyViscosity,0,10);this.#a=field(acceleration,3);const n=this.#n;
  if(!['auto','iterative','spectral'].includes(pressureSolver))fail('unknown pressure solver');if(pressureSolver==='spectral'&&(size&(size-1))!==0)fail('spectral pressure requires a power-of-two grid');
  if(typeof pressureReuse!=='boolean')fail('pressureReuse must be boolean');this.#pressureReuse=pressureReuse;if(typeof pressureOrbitReduction!=='boolean')fail('pressureOrbitReduction must be boolean');this.#pressureOrbitReduction=pressureOrbitReduction;if(typeof pressureCompact!=='boolean')fail('pressureCompact must be boolean');this.#pressureCompact=pressureCompact;
  if(typeof uniformReduction!=='boolean')fail('uniformReduction must be boolean');this.#reduction=uniformReduction;if(typeof blockReduction!=='boolean')fail('blockReduction must be boolean');this.#localReduction=blockReduction;
  if(uniformReduction&&constant(solid,n,0,1)===0){
   const values=[constant(u,n),constant(v,n),constant(w,n)];
   if(values.every(x=>x!==null&&!Object.is(x,-0))){
    const m=constant(marker,n,0,1);this.#constant=Float64Array.from([...values,m??0]);
    if(m===null||Object.is(m,-0)){this.#marker=field(marker,n,0,1);this.#compactMarkerVolume=this.#volume(this.#marker);}
    return;
   }
  }
  this.#fluid=Uint8Array.from(field(solid,n,0,1),x=>{if(x!==0&&x!==1)fail('binary solid mask');return 1-x});if(!this.#fluid.some(Boolean))fail('empty fluid domain');this.#hasSolids=this.#fluid.some(x=>x===0);if(pressureSolver==='spectral'&&this.#hasSolids)fail('spectral pressure requires no solid obstacles');this.#spectralEligible=pressureSolver!=='iterative'&&!this.#hasSolids&&(size&(size-1))===0;
  this.#next=Array.from({length:3},()=>new Int32Array(n));this.#prev=this.#next.map(()=>new Int32Array(n));this.#open=this.#next.map(()=>new Uint8Array(n));
  for(let z=0;z<size;z++)for(let y=0;y<size;y++)for(let x=0;x<size;x++){const k=(z*size+y)*size+x;const j=[(z*size+y)*size+(x+1)%size,(z*size+(y+1)%size)*size+x,((z+1)%size*size+y)*size+x];for(let d=0;d<3;d++){this.#next[d][k]=j[d];this.#prev[d][j[d]]=k;this.#open[d][k]=this.#fluid[k]&&this.#fluid[j[d]]?1:0;}}
  this.#u=[u,v,w].map((a,d)=>field(a,n).map((x,k)=>x*this.#open[d][k]));this.#marker=field(marker,n,0,1).map((x,k)=>x*this.#fluid[k]);this.#zeroMarker=blockReduction&&this.#marker.every(x=>Object.is(x,0));this.#project(this.#u);this.#pressure=null;this.#refreshRest();if(blockReduction&&size>=8)this.#blocks=this.#makeBlocks();
 }
 // Fixed-size tiles are a work partition, not a coarser physical mesh.
 // All six face-neighbour tiles must share the exact same velocity tuple.
 // The advective and viscous differences are then identically zero at
 // every face in the tile. The global pressure projection remains mandatory.
 #makeBlocks(){const s=this.#size,b=4,n=Math.ceil(s/b),blocks=[];
  const id=(x,y,z)=>((z+n)%n*n+(y+n)%n)*n+(x+n)%n;
  for(let z=0;z<n;z++)for(let y=0;y<n;y++)for(let x=0;x<n;x++){
   const x0=x*b,x1=Math.min(s,x0+b),y0=y*b,y1=Math.min(s,y0+b),z0=z*b,z1=Math.min(s,z0+b),rows=[];
   for(let j=z0;j<z1;j++)for(let i=y0;i<y1;i++)rows.push((j*s+i)*s+x0);
   blocks.push({rows,width:x1-x0,neighbours:[id(x-1,y,z),id(x+1,y,z),id(x,y-1,z),id(x,y+1,z),id(x,y,z-1),id(x,y,z+1)]});
  }return blocks;
 }
 #classifyBlocks(q){const blocks=this.#blocks;if(!blocks)return null;
  const count=blocks.length,constant=new Uint8Array(count),mask=new Uint8Array(this.#n);let homogeneous=0,admitted=0;
  for(let i=0;i<count;i++){const {rows,width}=blocks[i],k0=rows[0],a=q[0][k0],b=q[1][k0],c=q[2][k0];if(Object.is(a,-0)||Object.is(b,-0)||Object.is(c,-0))continue;let ok=true;
   scan:for(const start of rows)for(let k=start;k<start+width;k++)if(!Object.is(q[0][k],a)||!Object.is(q[1][k],b)||!Object.is(q[2][k],c)){ok=false;break scan;}
   if(ok){constant[i]=1;homogeneous++;}
  }
  for(let i=0;i<count;i++){if(!constant[i])continue;const {rows,width,neighbours}=blocks[i],k=rows[0];
   if(!neighbours.every(j=>{const l=blocks[j].rows[0];return constant[j]&&q[0][l]===q[0][k]&&q[1][l]===q[1][k]&&q[2][l]===q[2][k];}))continue;
   for(const start of rows)mask.fill(1,start,start+width);admitted+=rows.length*width;
  }return {mask,homogeneous,admitted};
 }
 // Recompute only on construction or after a committed dense step.
 #refreshRest(){this.#restVolume=null;if(!this.#reduction||!this.#u.every(a=>a.every(x=>x===0&&!Object.is(x,-0))))return;this.#restVolume=this.#volume(this.#marker);}
 #volume(m){let total=0;for(const x of m)total+=x;return total*this.#h**3;}
 setAcceleration(a){this.#a=field(a,3);}
 #nextDt(left,rate){const accRate=this.#a.reduce((s,x)=>s+Math.abs(x),0)/this.#h;const dt=Math.min(left,.3/(rate||1e-30),accRate?Math.sqrt(.1/accRate):Infinity);if(!(dt>0)||left-dt===left)fail('step resolution');return dt;}
 #constantRate(a){let rate=6*this.#nu/this.#h**2;for(let d=0;d<3;d++)rate+=Math.abs(a[d])/this.#h;return rate;}
 #record(mode,count,markerPasses=mode==='dense'?count:0,blockStats=null){this.#work={mode,substeps:count,velocityFaceSlots:mode==='dense'?3*this.#n*count:0,markerFaceSlots:3*this.#n*markerPasses,pressureProjections:mode==='dense'?count:0,scalarVelocityUpdates:mode==='uniform'?3*count:0,blockScans:blockStats?.scans??0,homogeneousBlockVisits:blockStats?.homogeneous??0,locallyReducedCellVisits:blockStats?.admitted??0,pressureZeroRhs:blockStats?.zeroRhs??0,pressureSpectral:blockStats?.spectral??0,pressureIterative:blockStats?.iterative??0,pressureIterations:blockStats?.iterations??0,pressureOrbitCells:blockStats?.orbitCells??0,pressureOrbitAxes:blockStats?.orbitAxes??0,pressureMatvecs:blockStats?.matvecs??0,pressureWarmAccepted:blockStats?.warm??0,pressureRestarts:blockStats?.restarts??0,pressureReducedAxes:blockStats?.reducedAxes??0,pressureTransformedCells:blockStats?.transformedCells??0,pressureMaxResidual:blockStats?.residual??0,pressureVelocityMassNormBound:blockStats?.velocityBound??null,pressureMeanRhsMax:blockStats?.meanRhs??0,velocityStencilSlots:mode==='dense'?3*(this.#n*count-(blockStats?.admitted??0)):0};}
 workReport(){const buffers=this.#constant?[this.#constant,this.#a,this.#marker]:[this.#a,this.#fluid,...this.#next,...this.#prev,...this.#open,...this.#u,this.#marker,this.#pressure?.dims?this.#pressure.values:this.#pressure];return {representation:this.#constant?(this.#marker?'uniform-velocity':'uniform'):'dense',cells:this.#n,pressureStorageCells:this.#pressure?.dims?this.#pressure.values.length:(this.#pressure?.length??0),ownedTypedArrayBytes:buffers.reduce((sum,a)=>sum+(a?.byteLength??0),0)+(this.#pressurePlan?.bytes??0),lastStep:this.#work?{...this.#work}:null};}
 #stepReduced(duration,maxSubsteps,uniform){let left=duration,count=0;const a=uniform?this.#constant.slice():null;let m=uniform?this.#marker:null,markerPasses=0;const staticRate=6*this.#nu/this.#h**2;
  while(left>0){if(++count>maxSubsteps)fail('substep budget');const dt=this.#nextDt(left,uniform?this.#constantRate(a):staticRate);
   if(uniform){for(let d=0;d<3;d++)a[d]+=dt*this.#a[d];if(!a.every(Number.isFinite)||dt*this.#constantRate(a)>.95)fail('CFL after projection');if(m&&(a[0]!==0||a[1]!==0||a[2]!==0)){m=this.#transport(m,dt,a,true);markerPasses++;}}
   left=dt===left?0:left-dt;
  }
  if(uniform){this.#constant=a;if(markerPasses){this.#marker=m;this.#compactMarkerVolume=this.#volume(m);}}else this.#pressure=null;this.#time+=duration;this.#record(uniform?'uniform':'rest',count,markerPasses);return {...this.diagnostics(),substeps:count};
 }
 // Periodic adjacency in compact mode: no O(N^3) topology arrays are needed.
 #periodicNext(k,d){const s=this.#size,stride=d===0?1:d===1?s:s*s;return Math.floor(k/stride)%s===s-1?k-(s-1)*stride:k+stride;}
 #transport(m,dt,q,uniform=false){const transported=m.slice(),h=this.#h,n=this.#n;
  for(let d=0;d<3;d++)for(let k=0;k<n;k++){if(!uniform&&!this.#open[d][k])continue;const j=uniform?this.#periodicNext(k,d):this.#next[d][k],vel=uniform?q[d]:q[d][k],flux=dt*vel/h*(vel>=0?m[k]:m[j]);transported[k]-=flux;transported[j]+=flux;}
  if(transported.some(x=>!Number.isFinite(x)||x< -1e-6||x>1+1e-6))fail('marker bounds');return transported;
 }
 #div(q){const a=new Float64Array(this.#n);for(let k=0;k<a.length;k++)for(let d=0;d<3;d++)a[k]+=(q[d][k]-q[d][this.#prev[d][k]])/this.#h;return a}
 #project(q,previousPressure=null,pressureScale=1){const n=this.#n,h=this.#h,divergence=this.#div(q);
  // Periodic unobstructed domain: if divergence is exactly zero, the
  // zero pressure solution is already valid. No tolerance-based suppression.
  if((this.#localReduction||this.#spectralEligible)&&!this.#hasSolids&&divergence.every(x=>x===0))return {p:new Float64Array(n),residual:0,zeroRhs:true};
  let spectral=null,iterative=null,p;if(this.#spectralEligible){this.#pressurePlan??=new PeriodicPressurePlan3D(this.#size,h);spectral=this.#pressurePlan.solve(divergence,this.#prev);p=spectral.p;}else{
  const args={divergence,h,next:this.#next,prev:this.#prev,open:this.#open,previousPressure,pressureScale,compactOutput:this.#pressureCompact};iterative=this.#pressureOrbitReduction?(this.#orbitSolver??=createOrbitPressureSolver(this.#size,this.#open))(args):solveGraphPressure(args);p=iterative.p;}
  if(p.dims)applyCompactPressure(q,this.#open,p,this.#size,h);else for(let d=0;d<3;d++)for(let k=0;k<n;k++)q[d][k]=this.#open[d][k]?(q[d][k]-(p[this.#next[d][k]]-p[k])/h):0;
  let residual=0,scale=1,squared=0;for(const x of this.#div(q)){residual=Math.max(residual,Math.abs(x));if(spectral)squared+=x*x;}for(const a of q)for(const x of a)scale=Math.max(scale,Math.abs(x)/h);if(!Number.isFinite(residual)||residual>1e-6*scale)fail('pressure projection did not converge');return {p,residual,iterations:iterative?.iterations??0,orbitCells:iterative?.orbitCells??(iterative?n:0),orbitAxes:iterative?.orbitAxes??0,matvecs:iterative?.matvecs??0,warm:iterative?.warm??false,restarts:iterative?.restarts??0,spectral:!!spectral,dimensions:spectral?.dimensions,transformedCells:spectral?.transformedCells,meanRhs:spectral?.meanRhs,velocityBound:spectral?Math.sqrt(squared*this.#density*h**3/this.#pressurePlan.lambdaMin):null};
 }
 #rate(q){let rate=6*this.#nu/this.#h**2;for(const a of q){let m=0;for(const x of a)m=Math.max(m,Math.abs(x));rate+=m/this.#h;}return rate}
 step(duration,{maxSubsteps=128}={}){number(duration,1e-9,1);if(!Number.isInteger(maxSubsteps)||maxSubsteps<1||maxSubsteps>512)fail('substep budget');if(this.#constant)return this.#stepReduced(duration,maxSubsteps,true);if(this.#restVolume!==null&&this.#a.every(x=>x===0))return this.#stepReduced(duration,maxSubsteps,false);let q=this.#u.map(a=>a.slice()),m=this.#zeroMarker?this.#marker:this.#marker.slice(),pressure=this.#pressure,left=duration,count=0,markerPasses=0;const h=this.#h,n=this.#n,blockStats={scans:0,homogeneous:0,admitted:0,zeroRhs:0,spectral:0,iterative:0,iterations:0,orbitCells:0,orbitAxes:0,matvecs:0,warm:0,restarts:0,reducedAxes:0,transformedCells:0,residual:0,velocityBound:null,meanRhs:0};
  const oldPlan=this.#pressurePlan,oldWorkspace=oldPlan?.checkpoint();
  try{while(left>0){if(++count>maxSubsteps)fail('substep budget');const dt=this.#nextDt(left,this.#rate(q));const next=q.map(a=>a.slice()),local=this.#classifyBlocks(q);if(local){blockStats.scans++;blockStats.homogeneous+=local.homogeneous;blockStats.admitted+=local.admitted;}
   for(let d=0;d<3;d++)for(let k=0;k<n;k++){if(!this.#open[d][k])continue;if(local?.mask[k]){next[d][k]+=dt*(this.#a[d]+0);continue;}let rhs=this.#a[d];for(let e=0;e<3;e++){const j=this.#next[e][k],l=this.#prev[e][k],vel=e===d?q[d][k]:.25*(q[e][k]+q[e][this.#prev[e][k]]+q[e][this.#next[d][k]]+q[e][this.#prev[e][this.#next[d][k]]]);rhs-=vel*(vel>=0?q[d][k]-q[d][l]:q[d][j]-q[d][k])/h;rhs+=this.#nu*(q[d][j]-2*q[d][k]+q[d][l])/h**2;}next[d][k]+=dt*rhs;}
   const projection=this.#project(next,this.#pressureReuse&&!this.#spectralEligible?pressure:null,dt/this.#density);if(dt*this.#rate(next)>.95)fail('CFL after projection');if(projection.zeroRhs)blockStats.zeroRhs++;else if(projection.spectral){blockStats.spectral++;blockStats.reducedAxes+=3-projection.dimensions;blockStats.transformedCells+=projection.transformedCells;blockStats.velocityBound=Math.max(blockStats.velocityBound??0,projection.velocityBound);blockStats.meanRhs=Math.max(blockStats.meanRhs,Math.abs(projection.meanRhs));}else {blockStats.iterative++;blockStats.iterations+=projection.iterations;blockStats.orbitCells+=projection.orbitCells;blockStats.orbitAxes+=projection.orbitAxes;blockStats.matvecs+=projection.matvecs;blockStats.warm+=Number(projection.warm);blockStats.restarts+=projection.restarts;}blockStats.residual=Math.max(blockStats.residual,projection.residual);pressure=projection.p.dims?{dims:projection.p.dims,values:projection.p.values.map(x=>x*this.#density/dt)}:projection.p.map(x=>x*this.#density/dt);if(!this.#zeroMarker){m=this.#transport(m,dt,next);markerPasses++;}q=next;left=dt===left?0:left-dt;
  }}catch(error){if(oldPlan)oldPlan.rollback(oldWorkspace);this.#pressurePlan=oldPlan;throw error;}this.#u=q;this.#marker=m;this.#pressure=pressure;this.#time+=duration;this.#refreshRest();this.#record('dense',count,markerPasses,blockStats);return {...this.diagnostics(),substeps:count};
 }
 diagnostics(){if(this.#constant){const [u,v,w,m]=this.#constant;return {status:FLUIDS_PREVIEW_3D_STATUS,time:this.#time,maxDivergence:0,kineticEnergy:.5*this.#density*this.#h**3*this.#n*(u*u+v*v+w*w),markerVolume:this.#marker?this.#compactMarkerVolume:m*this.#n*this.#h**3};}if(this.#restVolume!==null)return {status:FLUIDS_PREVIEW_3D_STATUS,time:this.#time,maxDivergence:0,kineticEnergy:0,markerVolume:this.#restVolume};let divergence=0,energy=0,markerVolume=0;for(const x of this.#div(this.#u))divergence=Math.max(divergence,Math.abs(x));for(const a of this.#u)for(const x of a)energy+=x*x;for(const x of this.#marker)markerVolume+=x;return {status:FLUIDS_PREVIEW_3D_STATUS,time:this.#time,maxDivergence:divergence,kineticEnergy:.5*this.#density*this.#h**3*energy,markerVolume:markerVolume*this.#h**3};}
 /** Read one cell without materializing the full observation. u/v/w are
  * the outgoing staggered faces, not a cell-centred velocity. */
 sampleCell(x,y,z){const s=this.#size;if(![x,y,z].every(i=>Number.isInteger(i)&&i>=0&&i<s))fail('cell coordinates');const k=(z*s+y)*s+x;
  if(this.#constant){const [u,v,w,m]=this.#constant;return {u,v,w,marker:this.#marker?.[k]??m,pressure:0,solid:0};}
  return {u:this.#u[0][k],v:this.#u[1][k],w:this.#u[2][k],marker:this.#marker[k],pressure:pressureAt(this.#pressure,k,s),solid:1-this.#fluid[k]};
 }
 snapshot(){if(this.#constant){const [u,v,w,m]=this.#constant,n=this.#n;return {size:this.#size,time:this.#time,u:new Float64Array(n).fill(u),v:new Float64Array(n).fill(v),w:new Float64Array(n).fill(w),marker:this.#marker?.slice()??new Float64Array(n).fill(m),pressure:new Float64Array(n),solid:new Uint8Array(n)};}return {size:this.#size,time:this.#time,u:this.#u[0].slice(),v:this.#u[1].slice(),w:this.#u[2].slice(),marker:this.#marker.slice(),pressure:expandPressure(this.#pressure,this.#size),solid:Uint8Array.from(this.#fluid,x=>1-x)};}
}
