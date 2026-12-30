// HYDROS textile dynamics v1. Prepared anisotropic membrane, SI coordinates.
// User-scheduled steps. Topology and rest metrics are frozen at construction.
const valid=(ok,name)=>{if(!ok)throw new RangeError('textile dynamics: '+name);};
const finite=Number.isFinite;
const bounded=x=>finite(x)&&Math.abs(x)<=1e6;
const sequence=a=>Array.isArray(a)||ArrayBuffer.isView(a)&&!(a instanceof DataView);
function check(a,width,max,label,accept){
  valid(sequence(a)&&a.length%width===0&&a.length<=max*width,label);
  for(let i=0;i<a.length;i++)valid(accept(a[i]),label);
}
function dist2(x,a,b){
  const u=x[a]-x[b],v=x[a+1]-x[b+1],w=x[a+2]-x[b+2];
  return u*u+v*v+w*w;
}

function prepare(r,tri,uv,mass,seams,warp,weft,shear,bend){
  const pairs=new Map(),edges=[],hinges=[],connected=new Set();
  const key=(a,b)=>Math.min(a,b)*65536+Math.max(a,b);
  for(let i=0;i<seams.length;i+=2)connected.add(key(seams[i],seams[i+1]));
  for(let i=0;i<tri.length;i+=3)for(let k=0;k<3;k++){
    const a=tri[i+k],b=tri[i+(k+1)%3],c=tri[i+(k+2)%3],id=key(a,b);
    const opposite=pairs.get(id);
    if(opposite!==undefined){
      if(opposite!==c&&opposite>=0&&bend>0){
        const d=Math.sqrt(dist2(r,3*c,3*opposite));
        if(d>1e-10)hinges.push(c,opposite,d,bend);
      }
      pairs.set(id,-1);
      continue;
    }
    const length=Math.sqrt(dist2(r,3*a,3*b));
    valid(length>1e-10,'zero rest edge');
    pairs.set(id,c);
    connected.add(id);
    // Squared directional strain weights. A 45-degree bias link samples
    // both axial responses and in-plane shear, without dividing by UV area.
    const u=uv?uv[2*a]-uv[2*b]:r[3*a]-r[3*b];
    const v=uv?uv[2*a+1]-uv[2*b+1]:r[3*a+1]-r[3*b+1];
    const x=u*u+v*v>1e-20?u*u/(u*u+v*v):.5,y=1-x;
    edges.push(a,b,length,weft*x*x+warp*y*y+2*shear*x*y);
  }
  // Opposite-vertex spans are a bounded discrete bending approximation.
  const links=new Float64Array(edges.length+hinges.length+2*seams.length);
  links.set(edges);links.set(hinges,edges.length);
  let length=edges.length+hinges.length;
  for(let i=0;i<seams.length;i+=2){
    links[length++]=seams[i];links[length++]=seams[i+1];
    links[length++]=0;links[length++]=1;
  }
  for(let i=0;i<links.length;i+=4){
    const a=links[i],b=links[i+1];
    links[i+3]/=mass[a]+mass[b]||1;
    links[i]=3*a;links[i+1]=3*b;
  }
  return {links,connected,edgeEnd:edges.length,seamStart:edges.length+hinges.length};
}

function project(x,r,w,links){
  for(let k=0;k<links.length;k+=4){
    const a=links[k],b=links[k+1],length=links[k+2];
    let u=x[b]-x[a],v=x[b+1]-x[a+1],z=x[b+2]-x[a+2];
    const d=Math.sqrt(u*u+v*v+z*z);
    if(d<1e-12){
      if(!length)continue;
      u=r[a]-r[b];v=r[a+1]-r[b+1];z=r[a+2]-r[b+2];
    }
    const s=links[k+3]*(d<1e-12?1:1-length/d);
    const da=s*w[a/3],db=s*w[b/3];
    x[a]+=u*da;x[a+1]+=v*da;x[a+2]+=z*da;
    x[b]-=u*db;x[b+1]-=v*db;x[b+2]-=z*db;
  }
}

function grid(n,r,layers,connected,thickness,maxPairs,self){
  let count=1;
  while(count<n*4)count*=2;
  const head=new Int32Array(count),next=new Int32Array(n),mask=count-1;
  const pairs=new Int32Array(2*maxPairs),sq=thickness*thickness;
  const hash=(i,j,k)=>(Math.imul(i,73856093)^Math.imul(j,19349663)^Math.imul(k,83492791))&mask;
  const h=0.5/thickness;
  return function detect(x,report){
    head.fill(-1);
    let used=0,work=0;
    const budget=n*16+8*maxPairs;
    // Cells have side 2*thickness, hence only the nearest eight cells
    // can contain a colliding point. Hash collisions get a distance check.
    search:for(let i=0;i<n;i++){
      const a=i*3,u=x[a]*h,v=x[a+1]*h,w=x[a+2]*h;
      const l=Math.floor(u-.5),m=Math.floor(v-.5),p=Math.floor(w-.5);
      const start=used;
      for(let j=0;j<8;j++){
        const bucket=hash(l+(j&1),m+((j>>1)&1),p+(j>>2));
        for(let b=head[bucket];b>=0;b=next[b]){
          if(++work>budget){report.truncated=true;break search;}
          const same=layers[i]===layers[b];
          if((same&&!self)||dist2(x,a,3*b)>=sq)continue;
          if((same&&dist2(r,a,3*b)<sq*2.25)||connected.has(b*65536+i))continue;
          let duplicate=false;
          for(let t=start;t<used;t+=2)if(pairs[t]===b){duplicate=true;break;}
          if(duplicate)continue;
          if(used===pairs.length||used-start>=64){report.truncated=true;break search;}
          pairs[used++]=b;pairs[used++]=i;
        }
      }
      const bucket=hash(Math.floor(u),Math.floor(v),Math.floor(w));
      next[i]=head[bucket];head[bucket]=i;
    }
    report.pairs=used/2;
    return pairs;
  };
}

function separate(x,w,pairs,n,h,layers,targets){
  for(let k=0;k<n*2;k+=2){
    const i=pairs[k],j=pairs[k+1],a=3*i,b=3*j,weight=w[i]+w[j];
    if(!weight)continue;
    let u=x[b]-x[a],v=x[b+1]-x[a+1],z=x[b+2]-x[a+2];
    let d=Math.sqrt(u*u+v*v+z*z);
    if(d>=h)continue;
    const scale=(h-d)/weight;
    if(d<1e-12){
      u=targets[b]-targets[a];v=targets[b+1]-targets[a+1];z=targets[b+2]-targets[a+2];
      d=Math.sqrt(u*u+v*v+z*z);
      if(d<1e-12){u=v=0;z=layers[i]>layers[j]?-1:1;d=1;}
    }
    const da=w[i]*scale/d,db=w[j]*scale/d;
    x[a]-=u*da;x[a+1]-=v*da;x[a+2]-=z*da;
    x[b]+=u*db;x[b+1]+=v*db;x[b+2]+=z*db;
  }
}

function contact(x,w,planes,friction,prior,last,target){
  for(let k=0;k<planes.length;k+=5){
    const i=planes[k],a=3*i,u=planes[k+1],v=planes[k+2],z=planes[k+3];
    const gap=planes[k+4]-u*x[a]-v*x[a+1]-z*x[a+2];
    if(gap<=0||!w[i])continue;
    const inv=1/(u*u+v*v+z*z),push=gap*inv;
    x[a]+=u*push;x[a+1]+=v*push;x[a+2]+=z*push;
    if(!friction)continue;
    // Relative tangential displacement to the moving support, capped
    // by the Coulomb coefficient times this sweep's normal correction.
    let dx=x[a]-prior[a]-target[a]+last[a];
    let dy=x[a+1]-prior[a+1]-target[a+1]+last[a+1];
    let dz=x[a+2]-prior[a+2]-target[a+2]+last[a+2];
    const normal=(dx*u+dy*v+dz*z)*inv;
    dx-=normal*u;dy-=normal*v;dz-=normal*z;
    const tangential=Math.sqrt(dx*dx+dy*dy+dz*dz);
    if(tangential>0){
      const f=Math.min(1,friction*gap*Math.sqrt(inv)/tangential);
      x[a]-=f*dx;x[a+1]-=f*dy;x[a+2]-=f*dz;
    }
  }
}

function capsuleContact(x,w,capsules,targets,resolve,budget,limit,overlap){
  if(resolve&&budget&&capsules.length)budget.fill(limit);
  let error=0;
  for(let k=0;k<capsules.length;k+=7){
    const l=capsules[k],m=capsules[k+1],n=capsules[k+2];
    const u=capsules[k+3]-l,v=capsules[k+4]-m,z=capsules[k+5]-n,r=capsules[k+6];
    const q=u*u+v*v+z*z,inv=q>1e-20?1/q:0;
    const minX=l+Math.min(u,0)-r,maxX=l+Math.max(u,0)+r;
    const minY=m+Math.min(v,0)-r,maxY=m+Math.max(v,0)+r;
    const minZ=n+Math.min(z,0)-r,maxZ=n+Math.max(z,0)+r;
    for(let a=0;a<x.length;a+=3){
      if(x[a]<minX||x[a]>maxX||x[a+1]<minY||x[a+1]>maxY||x[a+2]<minZ||x[a+2]>maxZ)continue;
      let dx=x[a]-l,dy=x[a+1]-m,dz=x[a+2]-n;
      const t=Math.max(0,Math.min(1,(dx*u+dy*v+dz*z)*inv));
      dx-=t*u;dy-=t*v;dz-=t*z;
      let d=Math.sqrt(dx*dx+dy*dy+dz*dz);
      if(d>=r)continue;
      const gap=r-d;
      if(!resolve){overlap[a/3]=Math.max(overlap[a/3],gap);error=Math.max(error,gap);continue;}
      if(!w[a/3])continue;
      // All supports share a vertex budget. Replenish only between sweeps.
      const push=budget?Math.min(gap,budget[a/3]):gap;
      if(!push)continue;
      if(budget)budget[a/3]-=push;
      if(d<1e-12){
        dx=targets[a]-l;dy=targets[a+1]-m;dz=targets[a+2]-n;
        const along=(dx*u+dy*v+dz*z)*inv;
        dx-=along*u;dy-=along*v;dz-=along*z;
        d=Math.sqrt(dx*dx+dy*dy+dz*dz);
        if(d<1e-12){
          dx=-v;dy=u;dz=0;d=Math.sqrt(dx*dx+dy*dy);
          if(d<1e-12){dx=1;dy=0;d=1;}
        }
      }
      x[a]+=push*dx/d;x[a+1]+=push*dy/d;x[a+2]+=push*dz/d;
    }
  }
  return error;
}

// Collapse sewn duplicates only for the final inequality sweeps. This lets
// stretch corrections move the entire sewn group, without tearing a seam.
function prepareLimiter(n,mass,seams,links,edgeEnd,maxStretch,sweeps,radius){
  const root=Int32Array.from({length:n},(_,i)=>i),size=new Uint32Array(n).fill(1);
  function find(i){
    while(i!==root[i]){root[i]=root[root[i]];i=root[i];}
    return i;
  }
  for(let i=0;i<seams.length;i+=2){
    let a=find(seams[i]),b=find(seams[i+1]);
    if(a===b)continue;
    if(mass[a]>mass[b]||(mass[a]===mass[b]&&size[a]<size[b]))[a,b]=[b,a];
    root[b]=a;size[a]+=size[b];
  }
  const copies=[],weight=new Float64Array(n);
  for(let i=0;i<n;i++){
    const a=find(i);
    if(i===a)weight[i]=mass[i]/size[i];
    else if(mass[i])copies.push(3*i,3*a);
  }
  const pairs=new Uint32Array(copies),constraints=new Float64Array(maxStretch===undefined?0:edgeEnd);
  for(let k=0;k<constraints.length;k+=4){
    constraints[k]=3*root[links[k]/3];constraints[k+1]=3*root[links[k+1]/3];
    const max=(1+maxStretch)*links[k+2];
    constraints[k+2]=max;constraints[k+3]=max*max;
  }
  const bounded=radius!==undefined;
  const center=bounded&&pairs.length?new Float64Array(3*n):null;
  const margins=center?new Float64Array(n):null;
  function envelope(x,targets){
    for(let i=0;i<n;i++)if(weight[i]){
      const a=i*3,dx=x[a]-targets[a],dy=x[a+1]-targets[a+1],dz=x[a+2]-targets[a+2];
      const len=dx*dx+dy*dy+dz*dz;
      const limit=margins?Math.max(0,radius-margins[i]):radius;
      if(len>limit*limit){
        const scale=limit/Math.sqrt(len);
        x[a]=targets[a]+scale*dx;x[a+1]=targets[a+1]+scale*dy;x[a+2]=targets[a+2]+scale*dz;
      }
    }
  }
  return function reconcile(x,push,targets){
    if(center)center.set(targets);
    if(pairs.length){
      for(let k=0;k<pairs.length;k+=2){
        const b=pairs[k],a=pairs[k+1];
        if(!weight[a/3])continue;
        x[a]+=x[b];x[a+1]+=x[b+1];x[a+2]+=x[b+2];
        if(center){
          center[a]+=targets[b];center[a+1]+=targets[b+1];center[a+2]+=targets[b+2];
        }
        if(push){push[a]+=push[b];push[a+1]+=push[b+1];push[a+2]+=push[b+2];}
      }
      for(let i=0;i<n;i++)if(size[i]>1&&weight[i]){
        const a=3*i;
        x[a]/=size[i];x[a+1]/=size[i];x[a+2]/=size[i];
        if(center){
          center[a]/=size[i];center[a+1]/=size[i];center[a+2]/=size[i];
          const dx=center[a]-targets[a],dy=center[a+1]-targets[a+1],dz=center[a+2]-targets[a+2];
          margins[i]=Math.sqrt(dx*dx+dy*dy+dz*dz);
        }
      }
      if(center)for(let k=0;k<pairs.length;k+=2){
        const b=pairs[k],a=pairs[k+1];
        const dx=center[a]-targets[b],dy=center[a+1]-targets[b+1],dz=center[a+2]-targets[b+2];
        margins[a/3]=Math.max(margins[a/3],Math.sqrt(dx*dx+dy*dy+dz*dz));
      }
    }
    if(bounded)envelope(x,center||targets);
    for(let s=0;s<sweeps;s++){
      let changed=false;
      const reverse=bounded&&(s&1);
      const end=reverse?-4:constraints.length;
      for(let k=reverse?constraints.length-4:0;k!==end;k+=reverse?-4:4){
        const a=constraints[k],b=constraints[k+1];
        const u=x[b]-x[a],v=x[b+1]-x[a+1],z=x[b+2]-x[a+2];
        const d2=u*u+v*v+z*z;
        if(d2<=constraints[k+3])continue;
        let wa=weight[a/3],wb=weight[b/3];
        if(!(wa+wb))continue;
        // Prefer moving the other endpoint if one correction would undo
        // the support's outward push. Never unlock a pin to do so.
        if(push&&wa&&wb){
          const blockA=u*push[a]+v*push[a+1]+z*push[a+2]<0;
          const blockB=u*push[b]+v*push[b+1]+z*push[b+2]>0;
          if(blockA!==blockB){
            const bias=bounded ? .6 : 0;
            if(blockA)wa*=bias;else wb*=bias;
          }
        }
        const alpha=(1-constraints[k+2]/Math.sqrt(d2))/(wa+wb);
        const da=alpha*wa,db=alpha*wb;
        x[a]+=da*u;x[a+1]+=da*v;x[a+2]+=da*z;
        x[b]-=db*u;x[b+1]-=db*v;x[b+2]-=db*z;
        changed=true;
      }
      if(!changed)break;
      if(bounded)envelope(x,center||targets);
    }
    for(let k=0;k<pairs.length;k+=2){
      const b=pairs[k],a=pairs[k+1];
      x[b]=x[a];x[b+1]=x[a+1];x[b+2]=x[a+2];
    }
  };
}

// A shortening edge can form a two-segment ridge with height
// sqrt(restLength² - chord²) / 2. Prefer local peaks in compression.
// A taut patch and rigid changes of pose have no driving signal.
function prepareFolds(n,triangles,links,end,mass,gain,cap){
  const tri=new Uint32Array(triangles),normal=new Float64Array(3*n);
  const height=new Float64Array(n),sum=new Float64Array(n),degree=new Uint32Array(n);
  for(let k=0;k<end;k+=4){degree[links[k]/3]++;degree[links[k+1]/3]++;}
  return function buckle(x,target,fold){
    height.fill(0);sum.fill(0);normal.fill(0);
    for(let k=0;k<end;k+=4){
      const a=links[k],b=links[k+1],length=links[k+2];
      const deficit=length*length-dist2(target,a,b);
      if(deficit<=1e-6*length*length)continue;
      const h=.5*Math.sqrt(deficit);
      if(mass[a/3])height[a/3]=Math.max(height[a/3],h);
      if(mass[b/3])height[b/3]=Math.max(height[b/3],h);
    }
    for(let k=0;k<end;k+=4){
      const i=links[k]/3,j=links[k+1]/3;
      sum[i]+=height[j];sum[j]+=height[i];
    }
    for(let k=0;k<tri.length;k+=3){
      const a=3*tri[k],b=3*tri[k+1],c=3*tri[k+2];
      const u=target[b]-target[a],v=target[b+1]-target[a+1],w=target[b+2]-target[a+2];
      const l=target[c]-target[a],m=target[c+1]-target[a+1],p=target[c+2]-target[a+2];
      const nx=v*p-w*m,ny=w*l-u*p,nz=u*m-v*l;
      for(let j=k;j<k+3;j++){
        const d=3*tri[j];
        normal[d]+=nx;normal[d+1]+=ny;normal[d+2]+=nz;
      }
    }
    for(let i=0;i<n;i++){
      if(!height[i])continue;
      const ridge=height[i]-sum[i]/degree[i];
      if(ridge<=0)continue;
      const a=3*i,u=normal[a],v=normal[a+1],w=normal[a+2];
      const d=Math.sqrt(u*u+v*v+w*w);
      if(d<1e-12)continue;
      const existing=((x[a]-target[a])*u+(x[a+1]-target[a+1])*v+(x[a+2]-target[a+2])*w)/d;
      const amount=Math.max(0,Math.min(cap,gain*ridge)-Math.max(0,existing));
      fold[i]=amount;
      x[a]+=u*amount/d;x[a+1]+=v*amount/d;x[a+2]+=w*amount/d;
    }
  };
}

const empty=[];
export function createTextileDynamics({
  positions,triangles,rest=positions,uv,pins=empty,seams=empty,layers,
  warp=.85,weft=.65,shear=.45,bend=.15,damping=.08,friction=.35,follow=.08,
  gravity=[0,-9.81,0],thickness=.004,iterations=3,selfCollision=true,
  maxPairs=32768,maxOffset=.12,maxSpeed=5,maxCapsulePush,
  maxStretch,stretchIterations=3,folds=0,maxFold=.004,correctionRadius
}){
  check(positions,3,65536,'positions',bounded);
  const n=positions.length/3,m=3*n,vertex=i=>Number.isInteger(i)&&i>=0&&i<n;
  check(rest,3,n,'rest',bounded);
  valid(n&&rest.length===m,'vertex count');
  if(uv!==undefined){check(uv,2,n,'uv',bounded);valid(uv.length===2*n,'uv');}
  check(triangles,3,131072,'triangles',vertex);
  check(pins,1,n,'pins',vertex);
  check(seams,2,65536,'seams',vertex);
  if(layers!==undefined){
    check(layers,1,n,'layers',i=>Number.isInteger(i)&&i>=0&&i<65536);
    valid(layers.length===n,'layers');
  }
  check(gravity,3,1,'gravity',bounded);
  valid(gravity.length===3&&typeof selfCollision==='boolean','settings');
  for(const s of [warp,weft,shear,bend,damping,friction,follow])valid(finite(s)&&s>=0&&s<=1,'coefficient');
  valid(Number.isInteger(iterations)&&iterations>0&&iterations<=16,'iterations');
  valid(Number.isInteger(maxPairs)&&maxPairs>0&&maxPairs<=262144,'maxPairs');
  valid(bounded(maxOffset)&&maxOffset>0&&bounded(maxSpeed)&&maxSpeed>0,'motion bounds');
  valid(bounded(thickness)&&thickness>=0,'thickness');

  valid(maxCapsulePush===undefined||bounded(maxCapsulePush)&&maxCapsulePush>=0,'maxCapsulePush');
  valid(correctionRadius===undefined||bounded(correctionRadius)&&correctionRadius>=0,'correctionRadius');
  valid(maxStretch===undefined||bounded(maxStretch)&&maxStretch>=0,'maxStretch');
  valid(Number.isInteger(stretchIterations)&&stretchIterations>0&&stretchIterations<=16,'stretchIterations');
  valid(finite(folds)&&folds>=0&&folds<=1&&bounded(maxFold)&&maxFold>=0,'fold coefficients');
  const budget=maxCapsulePush===undefined?null:new Float64Array(n);
  const r=new Float64Array(rest),g=new Float64Array(gravity),layer=new Uint16Array(layers??n);
  const mass=new Uint8Array(n).fill(1);
  for(const i of pins)mass[i]=0;
  const {links,connected,edgeEnd,seamStart}=prepare(r,triangles,uv,mass,seams,warp,weft,shear,bend);
  const detect=thickness&&(selfCollision||layers)?grid(n,r,layer,connected,thickness,maxPairs,selfCollision):null;
  const x=new Float64Array(m),vel=new Float64Array(m);
  const prior=new Float64Array(positions),speed=new Float64Array(m),last=new Float64Array(positions);
  const limiter=maxStretch!==undefined||seams.length||correctionRadius!==undefined?
    prepareLimiter(n,mass,seams,links,edgeEnd,maxStretch,stretchIterations,correctionRadius):null;
  const buckle=folds&&maxFold?prepareFolds(n,triangles,links,edgeEnd,mass,folds,maxFold):null;
  const push=limiter?new Float64Array(m):null;
  const context={positions:x,previous:prior,targets:last,previousTargets:last,mass,dt:0};
  const report={strain:new Float32Array(n),compression:new Float32Array(n),
    penetration:new Float32Array(n),fold:new Float32Array(n),surface:null,maxStretch:0,
    positions:prior,velocities:speed,maxStrain:0,maxGap:0,maxPenetration:0,pairs:0,truncated:false};
  function validateTargets(targets){
    valid(sequence(targets)&&targets.length===m,'targets');
    for(let i=0;i<m;i++)valid(bounded(targets[i]),'targets');
  }
  function reset(targets=last){
    validateTargets(targets);
    last.set(targets);prior.set(last);speed.fill(0);
    report.strain.fill(0);report.compression.fill(0);report.penetration.fill(0);report.fold.fill(0);
    report.maxStretch=0;report.surface=null;
    report.maxStrain=report.maxGap=report.maxPenetration=report.pairs=0;
    report.truncated=false;
    return report;
  }
  function step({targets=last,planes=empty,capsules=empty,dt=1/60,surface}={}){
    valid(surface==null||typeof surface==='function','surface');
    validateTargets(targets);
    valid(finite(dt)&&dt>=1e-6&&dt<=.05,'dt');
    valid(sequence(planes)&&planes.length%5===0&&planes.length<=10*n,'planes');
    for(let k=0;k<planes.length;k+=5){
      const u=planes[k+1],v=planes[k+2],z=planes[k+3];
      valid(vertex(planes[k])&&finite(u)&&finite(v)&&finite(z)&&bounded(planes[k+4])&&
        Math.abs(u*u+v*v+z*z-1)<2.1e-5,'plane normal');
    }
    check(capsules,7,32,'capsules',bounded);
    for(let i=6;i<capsules.length;i+=7)valid(capsules[i]>0,'capsule radius');
    const damp=(1-damping)**(60*dt),pull=1-(1-follow)**(60*dt);
    for(let a=0;a<m;a+=3){
      for(let d=0;d<3;d++){
        const i=a+d;
        const advect=targets[i]-last[i];
        const predict=prior[i]+advect*(1-damp)+speed[i]*dt*damp+g[d]*dt*dt;
        x[i]=mass[a/3]?predict+pull*(targets[i]-predict):targets[i];
      }
    }
    report.pairs=0;report.truncated=false;report.fold.fill(0);
    let pairs;
    for(let pass=0;pass<iterations;pass++){
      project(x,r,mass,links);
      for(let i=0;i<m;i+=3){
        const dx=x[i]-targets[i],dy=x[i+1]-targets[i+1],dz=x[i+2]-targets[i+2];
        const q=dx*dx+dy*dy+dz*dz;
        if(q>maxOffset*maxOffset){
          const s=maxOffset/Math.sqrt(q);
          for(let d=i;d<i+3;d++)x[d]=targets[d]+(x[d]-targets[d])*s;
        }
      }
      if(buckle&&pass===iterations-1)buckle(x,targets,report.fold);
      if(detect){
        if(!pass)pairs=detect(x,report);
        separate(x,mass,pairs,report.pairs,thickness,layer,targets);
      }
      contact(x,mass,planes,friction,prior,last,targets);
      capsuleContact(x,mass,capsules,targets,true,budget,maxCapsulePush);
    }
    let observation=null;
    if(surface){
      if(push)push.set(x);
      context.targets=targets;context.dt=dt;
      observation=surface(context)??null;
      valid(observation===null||typeof observation==='object'&&typeof observation.then!=='function','surface report');
      for(let d=0;d<m;d++){
        valid(bounded(x[d]),'surface position');
        if(!mass[Math.floor(d/3)])x[d]=targets[d];
        if(push)push[d]=x[d]-push[d];
      }
    }
    if(limiter&&(maxStretch!==undefined||surface||buckle||correctionRadius!==undefined))limiter(x,surface?push:null,targets);
    for(let a=0;a<m;a+=3){
      const u=targets[a]-last[a],v=targets[a+1]-last[a+1],z=targets[a+2]-last[a+2];
      const dx=x[a]-prior[a]-u,dy=x[a+1]-prior[a+1]-v,dz=x[a+2]-prior[a+2]-z;
      const q=dx*dx+dy*dy+dz*dz;
      const s=q>maxSpeed*maxSpeed*dt*dt?maxSpeed/Math.sqrt(q):1/dt;
      vel[a]=u/dt+dx*s;vel[a+1]=v/dt+dy*s;vel[a+2]=z/dt+dz*s;
      valid(bounded(x[a])&&bounded(x[a+1])&&bounded(x[a+2])&&finite(s),'numeric overflow');
    }
    let strain=0,extension=0,gap=0,error=0;
    const tension=report.strain,compressed=report.compression,overlap=report.penetration;
    tension.fill(0);compressed.fill(0);overlap.fill(0);
    if(observation){
      const samples=observation.penetration;
      const residual=observation.maxResidual??observation.maxPenetration??0;
      valid(finite(residual)&&residual>=0,'surface residual');
      error=residual;
      if(samples!==undefined){
        valid(sequence(samples)&&samples.length===n,'surface samples');
        for(let i=0;i<n;i++){
          const value=samples[i];
          valid(bounded(value)&&value>=0,'surface penetration');
          overlap[i]=value;error=Math.max(error,value);
        }
      }
    }
    error=Math.max(error,capsuleContact(x,mass,capsules,targets,false,null,0,overlap));
    for(let k=0;k<edgeEnd;k+=4){
      const a=links[k],b=links[k+1],i=a/3,j=b/3;
      const e=Math.sqrt(dist2(x,a,b))/links[k+2]-1;
      strain=Math.max(strain,Math.abs(e));
      if(e>0){
        extension=Math.max(extension,e);
        tension[i]=Math.max(tension[i],e);tension[j]=Math.max(tension[j],e);
      }else{
        compressed[i]=Math.max(compressed[i],-e);compressed[j]=Math.max(compressed[j],-e);
      }
    }
    for(let k=seamStart;k<links.length;k+=4)gap=Math.max(gap,dist2(x,links[k],links[k+1]));
    for(let k=0;k<planes.length;k+=5){
      const i=planes[k],a=3*i;
      const depth=planes[k+4]-x[a]*planes[k+1]-x[a+1]*planes[k+2]-x[a+2]*planes[k+3];
      overlap[i]=Math.max(overlap[i],depth);error=Math.max(error,depth);
    }
    for(let k=0;k<2*report.pairs;k+=2){
      const i=pairs[k],j=pairs[k+1],depth=thickness-Math.sqrt(dist2(x,3*i,3*j));
      overlap[i]=Math.max(overlap[i],depth);overlap[j]=Math.max(overlap[j],depth);
      error=Math.max(error,depth);
    }
    report.surface=observation;report.maxStretch=extension;
    last.set(targets);prior.set(x);speed.set(vel);
    report.maxStrain=strain;report.maxGap=Math.sqrt(gap);report.maxPenetration=error;
    return report;
  }
  return {positions:prior,velocities:speed,step,reset};
}
