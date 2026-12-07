import {HydrosVelocityMoments as Moments} from './dispersio.js';
const fail=m=>{throw new RangeError('HYDROS INTENSIFICATIO: '+m);};
const finite=x=>typeof x==='number'&&Number.isFinite(x);
const vector=v=>v?.length===3&&Array.from(v).every(finite);
const same=(a,b)=>a&&b&&a.every((v,i)=>Object.is(v,b[i]));
function uniform(size,mass,v){return {v,m:Moments.fromUniform(size**3,mass,v),children:null,leaves:1,nodes:1};}
function join(size,mass,children){
 const v=children[0].v;
 if(v&&children.every(c=>same(v,c.v)))return uniform(size,mass,v);
 return {v:null,m:children.map(c=>c.m).reduce((a,b)=>a.merge(b)),children,leaves:children.reduce((n,c)=>n+c.leaves,0),nodes:1+children.reduce((n,c)=>n+c.nodes,0)};
}
function octants(fn){return Array.from({length:8},(_,i)=>fn(i&1,(i>>1)&1,(i>>2)&1));}
/** Fixed regular sample lattice, not a physical AMR mesh. Equal mass per cell.
 * Exact uniform blocks are implicit; all nonuniform detail is retained.
 * No physical time integration, spatial flux, or hidden clock.
 */
export class HydrosVelocityOctree {
 #size;#mass;#root;
 constructor({size,massPerCell=1,velocities}={}){
  if(!Number.isInteger(size)||size<1||size>64||(size&(size-1))!==0||!finite(massPerCell)||massPerCell<=0)fail('size or mass');
  if(velocities!==undefined&&velocities.length!==3*size**3)fail('velocity shape');
  this.#size=size;this.#mass=massPerCell;
  if(velocities===undefined){this.#root=uniform(size,massPerCell,[0,0,0]);return;}
  const at=(x,y,z)=>3*((z*size+y)*size+x);
  const build=(x,y,z,s)=>{
   const k=at(x,y,z),v=[velocities[k],velocities[k+1],velocities[k+2]];
   if(!vector(v))fail('nonfinite velocity');
   let equal=true;
   outer:for(let zz=z;zz<z+s;zz++)for(let yy=y;yy<y+s;yy++)for(let xx=x;xx<x+s;xx++){
    const j=at(xx,yy,zz);if(!Object.is(velocities[j],v[0])||!Object.is(velocities[j+1],v[1])||!Object.is(velocities[j+2],v[2])){equal=false;break outer;}
   }
   if(equal)return uniform(s,massPerCell,v);
   const h=s/2;return join(s,massPerCell,octants((i,j,k)=>build(x+i*h,y+j*h,z+k*h,h)));
  };this.#root=build(0,0,0,size);
 }
 #check(x,y,z){if(![x,y,z].every(v=>Number.isInteger(v)&&v>=0&&v<this.#size))fail('cell coordinates');}
 #route(x,y,z,h){return (x>=h?1:0)+(y>=h?2:0)+(z>=h?4:0);}
 sampleCell(x,y,z){
  this.#check(x,y,z);let s=this.#size,node=this.#root;
  while(node.children){s/=2;node=node.children[this.#route(x,y,z,s)];x%=s;y%=s;z%=s;}
  return node.v.slice();
 }
 /** Replace one physical sample; only its ancestor chain is recomputed.
  * Returns visited path length. All changes commit atomically after validation.
  */
 setVelocity(x,y,z,velocity){
  this.#check(x,y,z);if(!vector(velocity))fail('velocity');const v=Array.from(velocity);let visited=0;
  const update=(node,s,x,y,z)=>{
   visited++;if(same(node.v,v))return node;
   if(s===1)return uniform(1,this.#mass,v);
   const h=s/2,i=this.#route(x,y,z,h),children=node.children?node.children.slice():octants(()=>uniform(h,this.#mass,node.v));
   children[i]=update(children[i],h,x%h,y%h,z%h);return join(s,this.#mass,children);
  };this.#root=update(this.#root,this.#size,x,y,z);return visited;
 }
 report(){return this.#root.m.report();}
 workReport(){return {leaves:this.#root.leaves,momentNodes:this.#root.nodes};}
 /** Non-destructive projection view. A local RMS cap implies the same global
  * RMS cap for a disjoint partition in exact arithmetic. Optional maximum
  * pointwise bound uses equal masses and the CODEX XLIII inequality.
  * Floating estimates are not directed-rounded certificates.
  */
 partition({rmsToleranceMps=0,maxDeviationMps=Infinity}={}){
  if(!finite(rmsToleranceMps)||rmsToleranceMps<0||!(maxDeviationMps===Infinity||finite(maxDeviationMps)&&maxDeviationMps>=0))fail('tolerance');
  const blocks=[];let squared=0,maxBound=0,visited=0;
  const visit=(node,x,y,z,s)=>{
   visited++;const r=node.m.report(),rms=r.rmsDeviationMps,point=rms*Math.sqrt(r.count-1);
   if(!node.children||(rmsToleranceMps>0&&rms<=rmsToleranceMps&&point<=maxDeviationMps)){
    blocks.push({origin:[x,y,z],size:s,moments:r,maxDeviationBoundMps:point});squared+=2*r.unresolvedKineticJ;maxBound=Math.max(maxBound,point);return;
   }
   const h=s/2;for(let i=0;i<8;i++)visit(node.children[i],x+(i&1)*h,y+((i>>1)&1)*h,z+((i>>2)&1)*h,h);
  };visit(this.#root,0,0,0,this.#size);
  return {blocks,visited,squaredErrorKgM2ps2:squared,rmsErrorMps:Math.sqrt(squared/this.#root.m.report().massKg),maxDeviationBoundMps:maxBound};
 }
 /** Explicit dense observation, original samples rather than projected means. */
 snapshot(){
  const n=this.#size,a=new Float64Array(3*n**3);
  const visit=(node,x,y,z,s)=>{
   if(node.children){const h=s/2;for(let i=0;i<8;i++)visit(node.children[i],x+(i&1)*h,y+((i>>1)&1)*h,z+((i>>2)&1)*h,h);return;}
   for(let zz=z;zz<z+s;zz++)for(let yy=y;yy<y+s;yy++)for(let xx=x;xx<x+s;xx++){const k=3*((zz*n+yy)*n+xx);a[k]=node.v[0];a[k+1]=node.v[1];a[k+2]=node.v[2];}
  };visit(this.#root,0,0,0,n);return a;
 }
}
