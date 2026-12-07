// CODEX XLIII: mass-weighted velocity moments of disjoint samples, in SI.
// A summary is immutable and is not a fluid solver or a material stock.
const token=Symbol('DISPERSIO');
const fail=message=>{throw new RangeError('HYDROS DISPERSIO: '+message);};
const finite=x=>typeof x==='number'&&Number.isFinite(x);
const positive=x=>finite(x)&&x>0;
const vector=v=>v?.length===3&&Array.from(v).every(finite);
// Packed symmetric tensor: xx, yy, zz, xy, xz, yz.
const pairs=[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]];
const component=(a,i,j)=>i===j?a[i]:a[3+Math.min(i,j)+Math.max(i,j)-1];
export class HydrosVelocityMoments {
 #mass;#mean;#tensor;#count;
 constructor(key,mass,mean,tensor,count){
  if(key!==token||!positive(mass)||!vector(mean)||tensor.length!==6||!tensor.every(finite)||!Number.isSafeInteger(count)||count<1)fail('invalid or overflowing moments');
  const trace=tensor[0]+tensor[1]+tensor[2],bulk=.5*mass*(mean[0]**2+mean[1]**2+mean[2]**2);
  if(!finite(trace)||!finite(trace/mass)||!finite(bulk+trace/2)||!mean.every(x=>finite(mass*x)))fail('overflowing mechanical observables');
  this.#mass=mass;this.#mean=mean;this.#tensor=tensor;this.#count=count;
 }
 /** Exact uniform population, without materializing its samples. */
 static fromUniform(count,massPerSample,velocity){
  if(!Number.isSafeInteger(count)||count<1||!positive(massPerSample)||!vector(velocity))fail('uniform population');
  return new HydrosVelocityMoments(token,count*massPerSample,Array.from(velocity),[0,0,0,0,0,0],count);
 }
 /** Flat xyz velocities; positive scalar mass or one mass per sample. */
 static fromSamples(velocities,masses=1){
  const n=velocities?.length/3,scalar=typeof masses==='number';
  if(!Number.isSafeInteger(n)||n<1||(scalar?!positive(masses):masses?.length!==n))fail('sample shape or mass');
  let mass=0,x=0,y=0,z=0,xx=0,yy=0,zz=0,xy=0,xz=0,yz=0;
  for(let i=0;i<n;i++){
   const w=scalar?masses:masses[i],u=velocities[3*i],v=velocities[3*i+1],q=velocities[3*i+2];
   if(!positive(w)||!finite(u)||!finite(v)||!finite(q))fail('sample mass or velocity');
   if(i===0){mass=w;x=u;y=v;z=q;continue;}
   const total=mass+w,r=w/total,k=mass*r,dx=u-x,dy=v-y,dz=q-z;
   xx+=k*dx*dx;yy+=k*dy*dy;zz+=k*dz*dz;xy+=k*dx*dy;xz+=k*dx*dz;yz+=k*dy*dz;
   x+=r*dx;y+=r*dy;z+=r*dz;mass=total;
  }
  return new HydrosVelocityMoments(token,mass,[x,y,z],[xx,yy,zz,xy,xz,yz],n);
 }
 /** Mass of this velocity population, in kg. */
 get massKg(){return this.#mass;}
 /** Proportional statistical portion of the population. The result is one
  * continuum representative, not a reconstruction of constituent particles.
  * Mean is unchanged; extensive dispersion scales with mass.
  */
 massPortion(massKg){
  if(!positive(massKg)||massKg>this.#mass)fail('mass portion');
  return this.#scaledMass(massKg);
 }
 /** Statistical rescaling, not a physical creation or transfer of mass. */
 rescaleMass(massKg){
  if(!positive(massKg))fail('mass rescaling');
  if(this.#tensor.every(x=>x===0))return HydrosVelocityMoments.fromUniform(1,massKg,this.#mean);
  return this.#scaledMass(massKg);
 }
 #scaledMass(massKg){
  const ratio=massKg/this.#mass;
  if(!positive(ratio))fail('unrepresentable mass portion');
  return new HydrosVelocityMoments(token,massKg,this.#mean.slice(),this.#tensor.map(x=>ratio*x),1);
 }
 /** Caller guarantees disjoint groups at the same instant and in the same frame. */
 merge(other){
  if(!(other instanceof HydrosVelocityMoments)||other===this)fail('disjoint summary required');
  const mass=this.#mass+other.#mass,r=other.#mass/mass,k=this.#mass*r;
  const d=other.#mean.map((x,i)=>x-this.#mean[i]);
  return new HydrosVelocityMoments(token,mass,this.#mean.map((x,i)=>x+r*d[i]),pairs.map(([i,j],p)=>this.#tensor[p]+other.#tensor[p]+k*d[i]*d[j]),this.#count+other.#count);
 }
 /** Common affine map v'=scale*Q*v+delta; Q is a signed axis permutation.
  * No per-particle interactions or claim of a physical force/energy ledger.
  */
 transform({scale=1,axes=[1,2,3],delta=[0,0,0]}={}){
  if(!finite(scale)||!vector(delta)||axes?.length!==3||!Array.from(axes).every(a=>Number.isInteger(a)&&Math.abs(a)>=1&&Math.abs(a)<=3)||new Set(Array.from(axes,Math.abs)).size!==3)fail('invalid common affine map');
  const ids=Array.from(axes,a=>Math.abs(a)-1),sign=Array.from(axes,Math.sign);
  const mean=ids.map((i,j)=>scale*sign[j]*this.#mean[i]+delta[j]);
  const tensor=pairs.map(([i,j])=>scale*(scale*sign[i]*sign[j]*component(this.#tensor,ids[i],ids[j])));
  return new HydrosVelocityMoments(token,this.#mass,mean,tensor,this.#count);
 }
 report(){
  const m=this.#mass,v=this.#mean,c=this.#tensor,s=c[0]+c[1]+c[2],bulk=.5*m*(v[0]**2+v[1]**2+v[2]**2);
  return {count:this.#count,massKg:m,meanVelocityMps:v.slice(),momentumKgMps:v.map(x=>m*x),dispersionKgM2ps2:c.slice(),covarianceM2ps2:c.map(x=>x/m),resolvedKineticJ:bulk,unresolvedKineticJ:s/2,totalKineticJ:bulk+s/2,rmsDeviationMps:Math.sqrt(s/m)};
 }
}
