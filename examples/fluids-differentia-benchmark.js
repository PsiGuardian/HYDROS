import {HydrosFluidsPreview3D} from '../fluids-preview3d.js';
import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
const size=32,n=size**3,make=(fn)=>Float64Array.from({length:n},(_,k)=>fn(k%size,Math.floor(k/size)%size,Math.floor(k/size**2)));
const cases=[
 {name:'local-shear-inviscid',options:()=>({u:make((x,y,z)=>y===0?.12:.025),viscosity:0})},
 {name:'local-shear-viscous',options:()=>({u:make((x,y,z)=>y===0?.12:.025),viscosity:1e-6,marker:make((x,y,z)=>z<16?.8:.1)})},
 {name:'localized-impulse',options:()=>({u:make((x,y,z)=>Math.abs(x-16)<2&&Math.abs(y-16)<2&&Math.abs(z-16)<2?.1:0),viscosity:1e-6})},
 {name:'distributed-flow',options:()=>({u:make((x,y,z)=>.1*Math.sin(y*Math.PI/16)),v:make((x,y,z)=>.1*Math.cos(z*Math.PI/16)),w:make((x,y,z)=>.1*Math.cos(x*Math.PI/16)),viscosity:1e-6})},
];
const steps=12,dt=.01,runs=5,median=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)];
function execute(c,blockReduction){const flow=new HydrosFluidsPreview3D({size,...c.options(),blockReduction});for(let i=0;i<3;i++)flow.step(dt);let reduced=0,stencils=0,faces=0,projections=0,zeroRhs=0,markerFaces=0;const start=performance.now();for(let i=0;i<steps;i++){flow.step(dt);const w=flow.workReport().lastStep;reduced+=w.locallyReducedCellVisits;stencils+=w.velocityStencilSlots;faces+=w.velocityFaceSlots;projections+=w.pressureProjections;zeroRhs+=w.pressureZeroRhs;markerFaces+=w.markerFaceSlots;}return {ms:performance.now()-start,reduced,stencils,faces,projections,zeroRhs,markerFaces,snapshot:flow.snapshot()};}
const rows=[];for(const c of cases){const samples=[[],[]];for(let i=0;i<runs;i++)for(const opt of (i%2?[false,true]:[true,false]))samples[opt?0:1].push(execute(c,opt));const [a,b]=samples.map(s=>({...s[0],ms:median(s.map(x=>x.ms))}));let maxFieldError=0;for(const k of ['u','v','w','marker','pressure'])for(let i=0;i<n;i++)maxFieldError=Math.max(maxFieldError,Math.abs(a.snapshot[k][i]-b.snapshot[k][i]));delete a.snapshot;delete b.snapshot;rows.push({name:c.name,size,steps,optimized:a,reference:b,stencilReduction:a.faces?1-a.stencils/a.faces:0,stepSpeedup:b.ms/a.ms,maxFieldError});}
console.log(JSON.stringify({runtime:process.version,cpu:cpus()[0]?.model,method:'median of 5 runs, alternating order; 3 warmup steps, 12 timed steps of 0.01 s, identical diagnostics and work observation; reference disables DIFFERENTIA reductions (local stencils, exact zero RHS, zero marker). Stencil slots are potential face slots, including closed faces; no obstacles in these scenarios. Global divergence is always checked; exact zero RHS may bypass the pressure solve.',rows},null,2));
