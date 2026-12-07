/** Fixed voxel MAC graph pressure. CORRECTIO + CONVERGENTIA.
 * The positive dimensionless graph Laplacian is unchanged. Scratch is local
 * to the solve; a rejected physical step cannot publish a pressure guess.
 */
export function solveGraphPressure({divergence,h,next,prev,open,previousPressure=null,pressureScale=1,multiplicity=1}) {
 const n=divergence.length,b=divergence.map(x=>-x*h*h),p=new Float64Array(n),r=b.slice(),s=new Float64Array(n),t=new Float64Array(n);
 const [nx,ny,nz]=next,[px,py,pz]=prev,[ox,oy,oz]=open;
 const dot=(a,b)=>{let v=0;for(let k=0;k<n;k++)v+=a[k]*b[k];return v;};
 // Same six face contributions, in the same arithmetic order as the reference.
 const apply=(a,out)=>{for(let k=0;k<n;k++){const l=px[k],m=py[k],j=pz[k],v=a[k];out[k]=(ox[k]*(v-a[nx[k]])+ox[l]*(v-a[l]))+(oy[k]*(v-a[ny[k]])+oy[m]*(v-a[m]))+(oz[k]*(v-a[nz[k]])+oz[j]*(v-a[j]));}};
 const bb=dot(b,b),tolerance=Math.max(1e-24/multiplicity,bb*1e-16);let rr=bb,warm=false,matvecs=0;
 if(previousPressure&&bb>tolerance){for(let k=0;k<n;k++)p[k]=previousPressure[k]*pressureScale;apply(p,t);matvecs++;let trial=0;for(let k=0;k<n;k++){const e=b[k]-t[k];trial+=e*e;}if(Number.isFinite(trial)&&trial<bb){for(let k=0;k<n;k++)r[k]=b[k]-t[k];rr=trial;warm=true;}else p.fill(0);}
 s.set(r);let iterations=0,restarts=0;
 while(rr>tolerance&&iterations<Math.min(600,n*multiplicity)){
  apply(s,t);matvecs++;const den=dot(s,t);if(!(den>0))break;
  const alpha=rr/den;let norm=0;for(let k=0;k<n;k++){p[k]+=alpha*s[k];r[k]-=alpha*t[k];norm+=r[k]*r[k];}iterations++;
  // Before admitting convergence, recompute the true residual. If recurrence
  // drift matters, restart within the same original iteration budget.
  if(norm<=tolerance){apply(p,t);matvecs++;norm=0;for(let k=0;k<n;k++){r[k]=b[k]-t[k];norm+=r[k]*r[k];}if(norm<=tolerance){rr=norm;break;}restarts++;s.set(r);rr=norm;continue;}
  const beta=norm/rr;for(let k=0;k<n;k++)s[k]=r[k]+beta*s[k];rr=norm;
 }
 return {p,iterations,matvecs,warm,restarts};
}

/** Exact axis periods on the fixed periodic Cartesian graph. A period must
 * divide the side length; every repeated slab is compared to its representative.
 */
function repeats(a,size,axis,period) {
 const stride=size**axis,block=period*stride,span=size*stride;
 for(let base=0;base<a.length;base+=span)
  for(let offset=block;offset<span;offset+=block)
   for(let j=0;j<block;j++)if(a[base+j]!==a[base+offset+j])return false;
 return true;
}
function geometricPeriods(size,open) {
 const divisors=Array.from({length:size-1},(_,i)=>i+1).filter(p=>size%p===0);
 return [0,1,2].map(axis=>{
  // The least period of a cyclic word divides every other valid period.
  const minimum=divisors.find(p=>open.every(a=>repeats(a,size,axis,p)))??size;
  return divisors.filter(p=>p%minimum===0);
 });
}
/** MEMORIA: the caller owns immutable topology for this solver's lifetime.
 * Only geometric eligibility is cached. Current RHS is checked every time.
 * Recreate the solver on topology changes. No global cache or physical state.
 */
export function createOrbitPressureSolver(size,open) {
 let periods=null;
 return args=>solvePeriodicQuotient(args,size,periods??=geometricPeriods(size,open));
}
/** Standalone path: recompute geometric eligibility for mutable caller arrays. */
export function solveOrbitPressure(args,size) {
 return solvePeriodicQuotient(args,size,geometricPeriods(size,args.open));
}
function solvePeriodicQuotient(args,size,periods) {
 const {divergence:b,open,previousPressure}=args,n=b.length;
 const dims=periods.map((candidates,axis)=>candidates.find(p=>repeats(b,size,axis,p))??size);
 const [sx,sy,sz]=dims,m=sx*sy*sz;
 if(m===n)return {...solveGraphPressure({...args,previousPressure:previousPressure?.dims?expandPressure(previousPressure,size):previousPressure}),orbitCells:n,orbitAxes:0};
 const index=(x,y,z)=>(z*sy+y)*sx+x;
 const next=Array.from({length:3},()=>new Int32Array(m)),back=next.map(()=>new Int32Array(m)),edges=next.map(()=>new Uint8Array(m));
 const rhs=new Float64Array(m),guess=previousPressure?new Float64Array(m):null;
 for(let z=0;z<sz;z++)for(let y=0;y<sy;y++)for(let x=0;x<sx;x++){
  const k=index(x,y,z),j=(z*size+y)*size+x;
  rhs[k]=b[j];if(guess)guess[k]=pressureAt(previousPressure,j,size);
  const a=[index((x+1)%sx,y,z),index(x,(y+1)%sy,z),index(x,y,(z+1)%sz)];
  for(let d=0;d<3;d++){next[d][k]=a[d];back[d][a[d]]=k;edges[d][k]=open[d][j];}
 }
 const result=solveGraphPressure({...args,divergence:rhs,next,prev:back,open:edges,previousPressure:guess,multiplicity:n/m});
 const p=args.compactOutput?{values:result.p,dims}:new Float64Array(n);
 if(!args.compactOutput)for(let z=0;z<size;z++)for(let y=0;y<size;y++)for(let x=0;x<size;x++)p[(z*size+y)*size+x]=result.p[index(x%sx,y%sy,z%sz)];
 return {...result,p,orbitCells:m,orbitAxes:dims.filter(v=>v===1).length};
}

/** RECONSTRUCTIO: internal pressure storage, x-fastest, exact periodic quotient.
 * Dense Float64Array remains the default standalone solver return contract.
 */
export function pressureAt(p,k,size) {
 if(!p?.dims)return p?.[k]??0;
 const [sx,sy,sz]=p.dims,x=k%size,y=Math.floor(k/size)%size,z=Math.floor(k/(size*size));
 return p.values[((z%sz)*sy+y%sy)*sx+x%sx];
}
export function expandPressure(p,size) {
 if(!p?.dims)return p?.slice()??new Float64Array(size**3);
 const [sx,sy,sz]=p.dims,plane=size*size,out=new Float64Array(plane*size);
 for(let z=0;z<sz;z++){
  const start=z*plane;
  for(let y=0;y<sy;y++){
   const row=start+y*size,source=(z*sy+y)*sx;
   out.set(p.values.subarray(source,source+sx),row);
   for(let length=sx;length<size;length*=2)out.copyWithin(row+length,row,row+Math.min(length,size-length));
  }
  for(let rows=sy;rows<size;rows*=2)out.copyWithin(start+rows*size,start,start+Math.min(rows,size-rows)*size);
 }
 for(let planes=sz;planes<size;planes*=2)out.copyWithin(planes*plane,0,Math.min(planes,size-planes)*plane);
 return out;
}
/** Compute each periodic gradient once, then apply to every physical face.
 * Preserve the same subtraction, division and impermeable face conditions.
 */
export function applyCompactPressure(q,open,p,size,h) {
 const [sx,sy,sz]=p.dims,a=p.values,gradient=new Float64Array(a.length);
 for(let d=0;d<3;d++){
  for(let z=0;z<sz;z++)for(let y=0;y<sy;y++)for(let x=0;x<sx;x++){
   const k=(z*sy+y)*sx+x,j=d===0?(z*sy+y)*sx+(x+1)%sx:d===1?(z*sy+(y+1)%sy)*sx+x:((z+1)%sz*sy+y)*sx+x;
   gradient[k]=(a[j]-a[k])/h;
  }
  const v=q[d],mask=open[d];let k=0;
  for(let z=0;z<size;z++)for(let y=0;y<size;y++){
   const row=((z%sz)*sy+y%sy)*sx;
   for(let x=0;x<size;x+=sx)for(let i=0;i<sx;i++,k++)v[k]=mask[k]?v[k]-gradient[row+i]:0;
  }
 }
}
