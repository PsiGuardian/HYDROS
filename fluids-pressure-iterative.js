/** Fixed voxel MAC graph pressure. CORRECTIO + CONVERGENTIA.
 * The positive dimensionless graph Laplacian is unchanged. Scratch is local
 * to the solve; a rejected physical step cannot publish a pressure guess.
 */
export function solveGraphPressure({divergence,h,next,prev,open,previousPressure=null,pressureScale=1}) {
 const n=divergence.length,b=divergence.map(x=>-x*h*h),p=new Float64Array(n),r=b.slice(),s=new Float64Array(n),t=new Float64Array(n);
 const [nx,ny,nz]=next,[px,py,pz]=prev,[ox,oy,oz]=open;
 const dot=(a,b)=>{let v=0;for(let k=0;k<n;k++)v+=a[k]*b[k];return v;};
 // Same six face contributions, in the same arithmetic order as the reference.
 const apply=(a,out)=>{for(let k=0;k<n;k++){const l=px[k],m=py[k],j=pz[k],v=a[k];out[k]=(ox[k]*(v-a[nx[k]])+ox[l]*(v-a[l]))+(oy[k]*(v-a[ny[k]])+oy[m]*(v-a[m]))+(oz[k]*(v-a[nz[k]])+oz[j]*(v-a[j]));}};
 const bb=dot(b,b),tolerance=Math.max(1e-24,bb*1e-16);let rr=bb,warm=false,matvecs=0;
 if(previousPressure&&bb>tolerance){for(let k=0;k<n;k++)p[k]=previousPressure[k]*pressureScale;apply(p,t);matvecs++;let trial=0;for(let k=0;k<n;k++){const e=b[k]-t[k];trial+=e*e;}if(Number.isFinite(trial)&&trial<bb){for(let k=0;k<n;k++)r[k]=b[k]-t[k];rr=trial;warm=true;}else p.fill(0);}
 s.set(r);let iterations=0,restarts=0;
 while(rr>tolerance&&iterations<Math.min(600,n)){
  apply(s,t);matvecs++;const den=dot(s,t);if(!(den>0))break;
  const alpha=rr/den;let norm=0;for(let k=0;k<n;k++){p[k]+=alpha*s[k];r[k]-=alpha*t[k];norm+=r[k]*r[k];}iterations++;
  // Before admitting convergence, recompute the true residual. If recurrence
  // drift matters, restart within the same original iteration budget.
  if(norm<=tolerance){apply(p,t);matvecs++;norm=0;for(let k=0;k<n;k++){r[k]=b[k]-t[k];norm+=r[k]*r[k];}if(norm<=tolerance){rr=norm;break;}restarts++;s.set(r);rr=norm;continue;}
  const beta=norm/rr;for(let k=0;k<n;k++)s[k]=r[k]+beta*s[k];rr=norm;
 }
 return {p,iterations,matvecs,warm,restarts};
}
