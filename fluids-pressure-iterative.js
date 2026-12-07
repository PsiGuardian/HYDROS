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

/** ORBITA: exact translation quotient for the fixed cubic periodic MAC graph.
 * Check RHS and every oriented edge, not just the voxel shape. No approximate
 * equality, no changed spatial resolution. A collapsed direction gives a loop
 * with zero Laplacian contribution; parallel edges retain their multiplicity.
 */
export function solveOrbitPressure(args,size) {
 const {divergence:b,open,prev,previousPressure}=args,n=b.length;
 const dims=[size,size,size];
 for(let d=0;d<3;d++){
  const p=prev[d];let ok=true;
  for(let k=0;k<n;k++)if(b[k]!==b[p[k]]){ok=false;break;}
  if(ok)for(let e=0;e<3&&ok;e++)for(let k=0;k<n;k++)if(open[e][k]!==open[e][p[k]]){ok=false;break;}
  if(ok)dims[d]=1;
 }
 const [sx,sy,sz]=dims,m=sx*sy*sz;
 if(m===n)return {...solveGraphPressure(args),orbitCells:n,orbitAxes:0};
 const index=(x,y,z)=>(z*sy+y)*sx+x;
 const next=Array.from({length:3},()=>new Int32Array(m)),back=next.map(()=>new Int32Array(m)),edges=next.map(()=>new Uint8Array(m));
 const rhs=new Float64Array(m),guess=previousPressure?new Float64Array(m):null;
 for(let z=0;z<sz;z++)for(let y=0;y<sy;y++)for(let x=0;x<sx;x++){
  const k=index(x,y,z),j=(z*size+y)*size+x;
  rhs[k]=b[j];if(guess)guess[k]=previousPressure[j];
  const a=[index((x+1)%sx,y,z),index(x,(y+1)%sy,z),index(x,y,(z+1)%sz)];
  for(let d=0;d<3;d++){next[d][k]=a[d];back[d][a[d]]=k;edges[d][k]=open[d][j];}
 }
 const result=solveGraphPressure({...args,divergence:rhs,next,prev:back,open:edges,previousPressure:guess,multiplicity:n/m});
 const p=new Float64Array(n);
 for(let z=0;z<size;z++)for(let y=0;y<size;y++)for(let x=0;x<size;x++)p[(z*size+y)*size+x]=result.p[index(x%sx,y%sy,z%sz)];
 return {...result,p,orbitCells:m,orbitAxes:dims.filter(v=>v===1).length};
}
