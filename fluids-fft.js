// Radix-2 Fourier transform of a strided line; inverse normalization per dimension.
export function fftLine(r,i,offset,stride,n,inverse){
 // The butterflies at one stage are independent. Compute each twiddle
 // once per stage, not once per group. The recurrence and butterfly
 // arithmetic are unchanged, with no persistent twiddle table.
 for(let j=1,k=0;j<n;j++){let bit=n>>1;for(;k&bit;bit>>=1)k^=bit;k^=bit;if(j<k){const a=offset+j*stride,b=offset+k*stride,ar=r[a],ai=i[a];r[a]=r[b];i[a]=i[b];r[b]=ar;i[b]=ai;}}
 for(let len=2;len<=n;len*=2){const angle=(inverse?2:-2)*Math.PI/len,cr=Math.cos(angle),ci=Math.sin(angle),half=len/2;let wr=1,wi=0;
  for(let j=0;j<half;j++){for(let start=j;start<n;start+=len){const a=offset+start*stride,b=a+half*stride,tr=wr*r[b]-wi*i[b],ti=wr*i[b]+wi*r[b],ar=r[a],ai=i[a];r[a]=ar+tr;i[a]=ai+ti;r[b]=ar-tr;i[b]=ai-ti;}const next=wr*cr-wi*ci;wi=wr*ci+wi*cr;wr=next;}}
 if(inverse)for(let j=0;j<n;j++){r[offset+j*stride]/=n;i[offset+j*stride]/=n}
}

/** SPECTRUM / SEPARATIO: periodic uniform cubic MAC pressure.
 * Solves Δ_h p = divergence; p has zero mean. Exact invariant axes are
 * omitted; never use this plan for voxel obstacles or a nonperiodic stencil.
 * Work arrays are owned by this plan, never exposed to callers.
 */
export class PeriodicPressurePlan3D {
 #size;#n;#eig;#workspaces=[null,null,null,null];
 constructor(size,h){
  if(!Number.isInteger(size)||size<4||size>32||(size&(size-1))!==0||!Number.isFinite(h)||h<=0)throw new RangeError('HYDROS spectral pressure: invalid periodic grid');
  this.#size=size;this.#n=size**3;this.#eig=Float64Array.from({length:size},(_,k)=>4*Math.sin(Math.PI*k/size)**2/h**2);
 }
 get bytes(){return this.#eig.byteLength+this.#workspaces.reduce((s,w)=>s+(w? w.r.byteLength+w.i.byteLength+w.inverse.byteLength:0),0);}
 get lambdaMin(){return this.#eig[1];}
 // The physical step owns commit. Roll back new workspace allocations if it fails.
 checkpoint(){return this.#workspaces.reduce((mask,w,d)=>w?mask|(1<<d):mask,0);}
 rollback(mask){for(let d=1;d<=3;d++)if(!(mask&(1<<d)))this.#workspaces[d]=null;}
 #workspace(dims){
  if(this.#workspaces[dims])return this.#workspaces[dims];const size=this.#size,eig=this.#eig,count=size**dims;
  const inverse=Float64Array.from({length:count},(_,k)=>{let l=0;for(let j=0;j<dims;j++){l+=eig[k%size];k=Math.floor(k/size);}return l===0?0:-1/l;});
  return this.#workspaces[dims]={r:new Float64Array(count),i:new Float64Array(count),inverse};
 }
 solve(divergence,previous){
  const size=this.#size,n=this.#n,axes=[];
  for(let d=0;d<3;d++){const prev=previous[d];let invariant=true;for(let k=0;k<n;k++)if(divergence[k]!==divergence[prev[k]]){invariant=false;break;}if(!invariant)axes.push(size**d);}
  const dims=axes.length,count=size**dims;let mean=0;
  if(dims===0)return {p:new Float64Array(n),dimensions:0,transformedCells:0,meanRhs:divergence[0]};
  const {r,i,inverse}=this.#workspace(dims);
  if(dims===3){r.set(divergence);for(let k=0;k<count;k++)mean+=r[k];}
  else for(let k=0;k<count;k++){let j=0,t=k;for(const stride of axes){j+=t%size*stride;t=Math.floor(t/size);}r[k]=divergence[j];mean+=r[k];}
  mean/=count;i.fill(0);
  const transform=backwards=>{for(let d=0,stride=1;d<dims;d++,stride*=size){const block=stride*size;for(let k=0;k<count;k+=block)for(let j=0;j<stride;j++)fftLine(r,i,k+j,stride,size,backwards);}};
  transform(false);r[0]=i[0]=0;for(let k=1;k<count;k++){r[k]*=inverse[k];i[k]*=inverse[k];}transform(true);
  const p=new Float64Array(n);
  if(dims===3)p.set(r);else for(let k=0;k<n;k++){let j=0,stride=1;for(const axis of axes){j+=(Math.floor(k/axis)%size)*stride;stride*=size;}p[k]=r[j];}
  return {p,dimensions:dims,transformedCells:count,meanRhs:mean};
 }
}
