// HYDROS textile v1. One externally scheduled quasistatic relaxation.
// Local half-spaces are supplied by the host, in the same SI frame as positions.
const finite=Number.isFinite;
const requireValue=(ok,key)=>{if(!ok)throw new RangeError('textile: '+key);};

function checkArray(values,stride,maxRows,key,valid){
  requireValue((Array.isArray(values)||ArrayBuffer.isView(values))&&
    Number.isInteger(values.length)&&values.length%stride===0&&values.length<=stride*maxRows,key);
  for(let i=0;i<values.length;i++)requireValue(valid(values[i],i),key);
}
function distance(x,a,b){
  const u=x[b]-x[a],v=x[b+1]-x[a+1],w=x[b+2]-x[a+2];
  return Math.sqrt(u*u+v*v+w*w);
}

// Equal weights for all unpinned vertices. Distinct triangles sharing one
// edge impose that extension constraint only once per sweep.
function edges(triangles,count,rest){
  const seen=new Set(),out=[];
  for(let i=0;i<triangles.length;i+=3)for(let k=0;k<3;k++){
    const a=triangles[i+k],b=triangles[i+(k+1)%3];
    const id=Math.min(a,b)*count+Math.max(a,b);
    if(seen.has(id))continue;
    seen.add(id);
    const length=distance(rest,3*a,3*b);
    requireValue(length>1e-10,'zero rest edge');
    out.push(3*a,3*b,length);
  }
  return out;
}

export function relaxTextile({
  positions,triangles,rest=positions,seams=[],pins=[],planes=[],
  gravity=[0,-9.81,0],dt=1/30,iterations=10,stiffness=.85,seamStiffness=1
}){
  const coordinate=x=>finite(x)&&Math.abs(x)<=1e6;
  checkArray(positions,3,65536,'positions',coordinate);
  checkArray(rest,3,65536,'rest',coordinate);
  requireValue(positions.length>0&&positions.length===rest.length,'vertex count');
  const n=positions.length/3,vertex=i=>Number.isInteger(i)&&i>=0&&i<n;
  checkArray(triangles,3,131072,'triangles',vertex);
  checkArray(seams,2,65536,'seams',vertex);
  checkArray(pins,1,n,'pins',vertex);
  checkArray(planes,5,131072,'planes',(x,k)=>k%5===0?vertex(x):coordinate(x));
  checkArray(gravity,3,1,'gravity',coordinate);
  requireValue(gravity.length===3&&finite(dt)&&dt>=0&&dt<=.1,'time step');
  requireValue(Number.isInteger(iterations)&&iterations>=1&&iterations<=64,'iterations');
  for(const s of [stiffness,seamStiffness])requireValue(finite(s)&&s>=0&&s<=1,'stiffness');
  for(let k=0;k<planes.length;k+=5){
    const norm=Math.hypot(planes[k+1],planes[k+2],planes[k+3]);
    requireValue(Math.abs(norm-1)<1e-5,'plane normal');
  }

  const x=new Float64Array(positions),fixed=new Uint8Array(n);
  for(const i of pins)fixed[i]=1;
  const links=edges(triangles,n,rest);
  for(let i=0;i<n;i++)if(!fixed[i]){
    for(let d=0;d<3;d++)x[3*i+d]+=.5*gravity[d]*dt*dt;
  }
  function project(a,b,length,gain){
    const lockA=fixed[a/3],lockB=fixed[b/3];
    if(lockA&&lockB)return;
    const r=distance(x,a,b);
    const scale=gain/(2-lockA-lockB);
    for(let d=0;d<3;d++){
      // If an edge has collapsed, separate along its ordered rest direction.
      const shift=scale*(r>0?(r-length)*((x[b+d]-x[a+d])/r)
        :length>0?rest[a+d]-rest[b+d]:0);
      if(!lockA)x[a+d]+=shift;
      if(!lockB)x[b+d]-=shift;
    }
  }
  function contacts(resolve){
    let max=0;
    for(let k=0;k<planes.length;k+=5){
      const a=3*planes[k],u=planes[k+1],v=planes[k+2],w=planes[k+3];
      const delta=planes[k+4]-(u*x[a]+v*x[a+1]+w*x[a+2]);
      if(delta>0){
        const q=u*u+v*v+w*w;
        if(resolve&&!fixed[a/3]){
          x[a]+=u*delta/q;x[a+1]+=v*delta/q;x[a+2]+=w*delta/q;
        }else max=Math.max(max,delta/Math.sqrt(q));
      }
    }
    return max;
  }
  for(let s=0;s<iterations;s++){
    for(let k=0;k<links.length;k+=3)project(links[k],links[k+1],links[k+2],stiffness);
    for(let k=0;k<seams.length;k+=2)project(3*seams[k],3*seams[k+1],0,seamStiffness);
    contacts(true);
  }

  // Recompute actual residuals after ALL constraints, including impossible pins.
  let maxStrain=0,maxGap=0;
  for(let k=0;k<links.length;k+=3){
    maxStrain=Math.max(maxStrain,Math.abs(distance(x,links[k],links[k+1])/links[k+2]-1));
  }
  for(let k=0;k<seams.length;k+=2)maxGap=Math.max(maxGap,distance(x,3*seams[k],3*seams[k+1]));
  const maxPenetration=contacts(false);
  requireValue(x.every(finite)&&finite(maxStrain)&&finite(maxGap)&&finite(maxPenetration),'numeric overflow');
  return {positions:x,maxStrain,maxGap,maxPenetration};
}
