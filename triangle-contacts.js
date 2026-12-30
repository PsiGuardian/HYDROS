// Triangle contacts v1. A contact sweep scheduled by the host, in metres.
// Topology is fixed. Bodies are kinematic. No renderer, clock or hidden step.
const check=(ok,name)=>{if(!ok)throw new RangeError('triangle contacts: '+name);};
const finite=x=>Number.isFinite(x)&&Math.abs(x)<=1e6;
const index=(x,n)=>Number.isInteger(x)&&x>=0&&x<n;
function verify(a,size,max,accept,label){
  check((Array.isArray(a)||ArrayBuffer.isView(a)&&!(a instanceof DataView))&&a.length%size===0&&a.length<=size*max,label);
  for(let i=0;i<a.length;i++)check(accept(a[i],i),label);
}


// Split by the longest extent of rest centroids. Refit swept boxes without
// rebuilding connectivity. Negative children encode terminal triangle ranges.
function hierarchy(rest,t){
  const count=t.length/3,order=Uint32Array.from({length:count},(_,i)=>i);
  const centers=new Float64Array(3*count);
  for(let j=0;j<t.length;j+=3)for(let k=0;k<3;k++)
    centers[j+k]=(rest[3*t[j]+k]+rest[3*t[j+1]+k]+rest[3*t[j+2]+k])/3;
  const left=[],right=[];
  function build(lo,hi){
    const node=left.length;
    left.push(~lo);right.push(hi);
    if(hi-lo<=6)return node;
    let axis=0,extent=-1;
    for(let d=0;d<3;d++){
      let min=Infinity,max=-Infinity;
      for(let j=lo;j<hi;j++){
        const s=centers[3*order[j]+d];
        if(s<min)min=s;if(s>max)max=s;
      }
      if(max-min>extent){axis=d;extent=max-min;}
    }
    const mid=(hi+lo)>>1;
    order.subarray(lo,hi).sort((a,b)=>centers[3*a+axis]-centers[3*b+axis]||a-b);
    left[node]=build(lo,mid);right[node]=build(mid,hi);
    return node;
  }
  build(0,count);
  const boxes=new Float64Array(left.length*6),faces=new Float64Array(count*6);
  function refit(x,old){
    for(let j=0;j<t.length;j+=3){
      const a=3*t[j],b=3*t[j+1],c=3*t[j+2];
      for(let k=0;k<3;k++){
        faces[j*2+k]=Math.min(x[a+k],x[b+k],x[c+k],old[a+k],old[b+k],old[c+k]);
        faces[j*2+k+3]=Math.max(x[a+k],x[b+k],x[c+k],old[a+k],old[b+k],old[c+k]);
      }
    }
    for(let node=left.length-1;node>=0;node--){
      const i=6*node,a=left[node],b=right[node];
      if(a>=0){
        for(let k=0;k<3;k++){
          boxes[i+k]=Math.min(boxes[a*6+k],boxes[b*6+k]);
          boxes[i+3+k]=Math.max(boxes[a*6+3+k],boxes[b*6+3+k]);
        }
      }else{
        const first=~a;
        for(let k=0;k<6;k++)boxes[i+k]=faces[order[first]*6+k];
        for(let j=first+1;j<b;j++){
          const src=order[j]*6;
          for(let k=0;k<3;k++){
            boxes[i+k]=Math.min(boxes[i+k],faces[src+k]);
            boxes[i+3+k]=Math.max(boxes[i+3+k],faces[src+3+k]);
          }
        }
      }
    }
  }
  return {refit,left,right,boxes,faces,order,stack:new Int32Array(32)};
}

// Signed volume of four linearly interpolated points, relative to face A.
function volume(now,old,i,x,y,a,b,c,s){
  const t=1-s;
  const u=t*y[a]+s*x[a],v=t*y[a+1]+s*x[a+1],w=t*y[a+2]+s*x[a+2];
  const bx=t*y[b]+s*x[b]-u,by=t*y[b+1]+s*x[b+1]-v,bz=t*y[b+2]+s*x[b+2]-w;
  const cx=t*y[c]+s*x[c]-u,cy=t*y[c+1]+s*x[c+1]-v,cz=t*y[c+2]+s*x[c+2]-w;
  return (t*old[i]+s*now[i]-u)*(by*cz-bz*cy)+(t*old[i+1]+s*now[i+1]-v)*(bz*cx-bx*cz)+(t*old[i+2]+s*now[i+2]-w)*(bx*cy-by*cx);
}

// Project the point to the moving face. Return the signed normal depth
// and barycentric coordinates. No edge extension outside the triangle.
function sample(now,old,i,x,y,a,b,c,s,out){
  const t=1-s;
  const u=t*y[a]+s*x[a],v=t*y[a+1]+s*x[a+1],w=t*y[a+2]+s*x[a+2];
  const bx=t*y[b]+s*x[b]-u,by=t*y[b+1]+s*x[b+1]-v,bz=t*y[b+2]+s*x[b+2]-w;
  const cx=t*y[c]+s*x[c]-u,cy=t*y[c+1]+s*x[c+1]-v,cz=t*y[c+2]+s*x[c+2]-w;
  const px=t*old[i]+s*now[i]-u,py=t*old[i+1]+s*now[i+1]-v,pz=t*old[i+2]+s*now[i+2]-w;
  const nx=by*cz-bz*cy,ny=bz*cx-bx*cz,nz=bx*cy-by*cx,area=nx*nx+ny*ny+nz*nz;
  if(area<1e-28)return -1;
  const l=1/Math.sqrt(area);
  out[7]=px*nx+py*ny+pz*nz;
  out[0]=l*nx;out[1]=l*ny;out[2]=l*nz;out[3]=l*out[7];
  const r=((py*cz-pz*cy)*nx+(pz*cx-px*cz)*ny+(px*cy-py*cx)*nz)/area;
  const q=((by*pz-bz*py)*nx+(bz*px-bx*pz)*ny+(bx*py-by*px)*nz)/area;
  out[4]=1-r-q;out[5]=r;out[6]=q;
  return Math.min(out[4],r,q)>=-1e-8?1:0;
}

export function createTriangleContacts({
  rest,triangles=[],seams=[],layers,bodyRest=[],bodyTriangles=[],bodyPairs,
  thickness=.004,self=true,interLayer=true,maxCorrection=.012,friction=.25,
  maxCandidates=24,bodySide=0,stride=1
}){
  verify(rest,3,65536,finite,'rest');
  verify(bodyRest,3,65536,finite,'bodyRest');
  const n=rest.length/3,m=bodyRest.length/3;
  check(n>0,'empty mesh');
  verify(triangles,3,131072,i=>index(i,n),'triangles');
  verify(bodyTriangles,3,131072,i=>index(i,m),'bodyTriangles');
  verify(seams,2,65536,i=>index(i,n),'seams');
  if(layers!==undefined){
    verify(layers,1,n,i=>index(i,65536),'layers');check(layers.length===n,'layers');
  }
  check(finite(thickness)&&thickness>0&&finite(maxCorrection)&&maxCorrection>=0,'clearance');
  check(friction>=0&&friction<=1&&finite(friction)&&[-1,0,1].includes(bodySide),'contact');
  check(Number.isInteger(maxCandidates)&&Number.isInteger(stride)&&index(maxCandidates-1,256)&&index(stride-1,64),'budget');
  check(typeof self==='boolean'&&typeof interLayer==='boolean','filters');
  const tri=Uint32Array.from(triangles),body=Uint32Array.from(bodyTriangles);
  const layer=layers===undefined?new Uint16Array(n):Uint16Array.from(layers);
  // Mark the current point’s one-ring once per query. CSR costs linear
  // storage and replaces three hash probes per candidate in dense folds.
  const row=new Uint32Array(n+1),neighbor=new Uint16Array(2*tri.length+seams.length);
  const mark=new Uint32Array(n);
  for(let k=0;k<tri.length;k++)row[tri[k]+1]+=2;
  for(let k=0;k<seams.length;k++)row[seams[k]+1]++;
  for(let i=1;i<=n;i++)row[i]+=row[i-1];
  const cursor=row.slice();
  function connect(i,j){neighbor[cursor[i]++]=j;neighbor[cursor[j]++]=i;}
  for(let k=0;k<tri.length;k+=3)for(let j=0;j<3;j++)connect(tri[k+j],tri[k+(j+1)%3]);
  for(let k=0;k<seams.length;k+=2)connect(seams[k],seams[k+1]);
  const clothTree=(self||interLayer)&&tri.length?hierarchy(rest,tri):null;
  const bodyTree=bodyPairs==null&&body.length?hierarchy(bodyRest,body):null;
  let offsets,external;
  if(bodyPairs!=null){
    verify(bodyPairs,2,1048576,(i,j)=>index(i,j%2?body.length/3:n),'bodyPairs');
    offsets=new Uint32Array(n+1);external=new Uint32Array(bodyPairs.length/2);
    for(let j=0;j<bodyPairs.length;j+=2)offsets[bodyPairs[j]+1]++;
    for(let i=1;i<=n;i++)offsets[i]+=offsets[i-1];
    const head=offsets.slice();
    for(let j=0;j<bodyPairs.length;j+=2)external[head[bodyPairs[j]]++]=bodyPairs[j+1];
  }
  const reference=Float64Array.from(rest),bind=Float64Array.from(bodyRest);
  let current=bind,previousBody=bind,phase=0;
  const penetration=new Float32Array(n),delta=new Float64Array(n*3);
  const active=new Int32Array(2*n),side=new Int8Array(2*n);
  const report={penetration,outOfBounds:0,body:0,self:0,interLayer:0,crossings:0,tested:0,ignored:0,degenerate:0,truncated:false,maxPenetration:0,maxResidual:0};
  const candidate=new Float64Array(8),best=new Float64Array(8),hit=new Float64Array(8);
  let now,old,weights,win,sign,depth,crossed,admitted;
  function clear(){
    penetration.fill(0);delta.fill(0);
    report.outOfBounds=report.body=report.self=report.interLayer=report.crossings=report.tested=report.ignored=report.degenerate=0;
    report.maxPenetration=report.maxResidual=0;report.truncated=false;
  }
  function reset(){
    active.fill(-1);side.fill(0);phase=0;clear();
  }
  reset();
  function coordinates(a,size){
    check((Array.isArray(a)||ArrayBuffer.isView(a))&&a.length===3*size,'size');
    for(let i=0;i<a.length;i++)if(!finite(a[i]))throw new RangeError('triangle contacts: coordinates');
  }
  function updateBody(x,y=x){
    coordinates(x,m);if(y!==x)coordinates(y,m);
    current=x;previousBody=y;
  }
  function consider(i,j,externalBody){
    const t=externalBody?body:tri,x=externalBody?current:now,y=externalBody?previousBody:old;
    const A=t[3*j],B=t[3*j+1],C=t[3*j+2],id=externalBody?i:n+i;
    if(!externalBody){
      const same=layer[i]===layer[A];
      if(i===A||i===B||i===C||!(same?self:interLayer)||
        mark[A]===i+1||mark[B]===i+1||mark[C]===i+1){
        report.ignored++;return;
      }
    }
    if(++admitted>maxCandidates){report.truncated=true;return;}
    report.tested++;
    const p=i*3,a=A*3,b=B*3,c=C*3;
    const inside=sample(now,old,p,x,y,a,b,c,1,candidate);
    if(inside<0){report.degenerate++;return;}
    const d=candidate[3];
    const forced=externalBody?bodySide:0;
    const retained=active[id]===j;
    let dir=forced||(retained?side[id]:0);
    if(dir&&thickness-dir*d<=depth)return;
    if(!inside&&Math.abs(d)<1e-14)return;
    const prior=(dir&&dir*d>0)?dir:volume(now,old,p,x,y,a,b,c,0);
    if(!dir)dir=Math.sign(prior);
    if(!dir){
      const basis=externalBody?bind:reference;
      dir=Math.sign(volume(reference,reference,p,basis,basis,a,b,c,1))||Math.sign(d)||1;
    }
    const amount=thickness-dir*d;
    if(amount<=depth)return;
    const crossing=dir*prior>=0&&dir*d<0;
    if(crossing){
      // A secant is exact for pure relative translation. Refine the
      // bracket for deforming faces, preserving time order even on a
      // wide sweep. Do not spend 12 iterations on a linear crossing.
      let lo=0,hi=1,at=prior/(prior-candidate[7]);
      const tolerance=1e-12*(Math.abs(prior)+Math.abs(candidate[7]));
      for(let k=0;k<12;k++){
        const dMid=dir*volume(now,old,p,x,y,a,b,c,at);
        if(Math.abs(dMid)<=tolerance)break;
        if(dMid>0)lo=at;
        else hi=at;
        at=(lo+hi)*.5;
      }
      const valid=sample(now,old,p,x,y,a,b,c,at,hit);
      if(valid!==1)return;
      if(!inside){
        candidate[4]=hit[4];candidate[5]=hit[5];candidate[6]=hit[6];
      }
    }else if(!inside||(!retained&&amount>Math.max(.06,thickness+maxCorrection)))return;
    if(!externalBody&&layer[i]===layer[A]){
      // Ignore same-sheet samples that are already coincident in the rest pose.
      let q=0;
      for(let k=0;k<3;k++){
        const u=reference[p+k]-candidate[4]*reference[a+k]-candidate[5]*reference[b+k]-candidate[6]*reference[c+k];
        q+=u*u;
      }
      if(q<2.25*thickness*thickness)return;
    }
    win=j;sign=dir;depth=amount;crossed=crossing;best.set(candidate);
  }
  function resolve(i,externalBody){
    const id=externalBody?i:i+n;
    active[id]=win;
    if(win<0)return;
    side[id]=sign;
    const t=externalBody?body:tri,x=externalBody?current:now,y=externalBody?previousBody:old;
    const a=3*t[3*win],b=3*t[3*win+1],c=3*t[3*win+2],p=3*i;
    if(externalBody)report.body++;
    else if(layer[i]===layer[a/3])report.self++;
    else report.interLayer++;
    if(crossed)report.crossings++;
    if(depth>report.maxPenetration)report.maxPenetration=depth;
    const u=best[4],v=best[5],w=best[6],nx=sign*best[0],ny=sign*best[1],nz=sign*best[2];
    const ma=externalBody?0:weights[a/3]*u,mb=externalBody?0:weights[b/3]*v,mc=externalBody?0:weights[c/3]*w;
    const sum=weights[i]+ma*u+mb*v+mc*w;
    if(sum<=1e-12)return;
    const dx=now[p]-old[p]-u*(x[a]-y[a])-v*(x[b]-y[b])-w*(x[c]-y[c]);
    const dy=now[p+1]-old[p+1]-u*(x[a+1]-y[a+1])-v*(x[b+1]-y[b+1])-w*(x[c+1]-y[c+1]);
    const dz=now[p+2]-old[p+2]-u*(x[a+2]-y[a+2])-v*(x[b+2]-y[b+2])-w*(x[c+2]-y[c+2]);
    const h=nx*dx+ny*dy+nz*dz,tx=dx-h*nx,ty=dy-h*ny,tz=dz-h*nz;
    const gain=Math.min(1,friction*depth/Math.max(1e-14,Math.sqrt(tx*tx+ty*ty+tz*tz)));
    for(let k=0;k<3;k++){
      const d=(depth*sign*best[k]-gain*(k===0?tx:k===1?ty:tz))/sum;
      delta[p+k]+=weights[i]*d;
      if(!externalBody){delta[a+k]-=ma*d;delta[b+k]-=mb*d;delta[c+k]-=mc*d;}
    }
  }
  function query(tree,i,ext){
    const p=3*i,margin=ext&&bodySide?Math.max(.06,thickness+maxCorrection):thickness;
    const X=Math.max(now[p],old[p])+margin,Y=Math.max(now[p+1],old[p+1])+margin,Z=Math.max(now[p+2],old[p+2])+margin;
    const x=Math.min(now[p],old[p])-margin,y=Math.min(now[p+1],old[p+1])-margin,z=Math.min(now[p+2],old[p+2])-margin;
    const {stack,boxes,faces,left,right,order}=tree;
    // Keep an active face during deep progressive separation even after
    // the point has crossed through the thin swept query slab.
    const retained=active[ext?i:n+i];
    if(retained>=0)consider(i,retained,ext);
    let head=1,work=0;stack[0]=0;
    while(head){
      if(++work>128+maxCandidates*16){report.truncated=true;return;}
      const node=stack[--head],a=node*6;
      if(boxes[a]>X||boxes[a+1]>Y||boxes[a+2]>Z||boxes[a+3]<x||boxes[a+4]<y||boxes[a+5]<z)continue;
      if(left[node]>=0){stack[head++]=left[node];stack[head++]=right[node];continue;}
      for(let k=~left[node];k<right[node];k++){
        const face=order[k],b=face*6;
        if(face===retained)continue;
        if(faces[b]>X||faces[b+1]>Y||faces[b+2]>Z||faces[b+3]<x||faces[b+4]<y||faces[b+5]<z)continue;
        consider(i,face,ext);
        if(admitted>maxCandidates)return;
      }
    }
  }
  function surface({positions,previous=positions,mass}){
    check(Array.isArray(positions)||positions instanceof Float32Array||positions instanceof Float64Array,'mutable XYZ');
    coordinates(positions,n);if(previous!==positions)coordinates(previous,n);
    if(current!==bind)coordinates(current,m);
    if(previousBody!==current&&previousBody!==bind)coordinates(previousBody,m);
    verify(mass,1,n,x=>finite(x)&&x>=0,'mass');check(mass.length===n,'mass');
    now=positions;old=previous;weights=mass;
    clear();
    if(bodyTree)bodyTree.refit(current,previousBody);
    if(clothTree)clothTree.refit(now,old);
    for(let i=0;i<n;i++){
      if(body.length){
        win=-1;depth=0;admitted=0;
        if(bodyTree)query(bodyTree,i,true);
        else for(let j=offsets[i];j<offsets[i+1];j++){
          consider(i,external[j],true);if(admitted>maxCandidates)break;
        }
        resolve(i,true);
      }
      if(clothTree&&i%stride===phase){
        win=-1;depth=0;admitted=0;
        for(let j=row[i];j<row[i+1];j++)mark[neighbor[j]]=i+1;
        query(clothTree,i,false);
        resolve(i,false);
      }
    }
    for(let p=0;p<3*n;p+=3){
      const u=delta[p],v=delta[p+1],w=delta[p+2],length=Math.sqrt(u*u+v*v+w*w);
      if(!length)continue;
      const scale=length>maxCorrection?maxCorrection/length:1;
      const x=now[p]+scale*u,y=now[p+1]+scale*v,z=now[p+2]+scale*w;
      if(!finite(x)||!finite(y)||!finite(z)){report.outOfBounds++;continue;}
      now[p]=x;now[p+1]=y;now[p+2]=z;
    }
    for(let id=0;id<2*n;id++){
      const j=active[id];
      if(j<0)continue;
      const ext=id<n,i=id%n;
      if(!ext&&i%stride!==phase)continue;
      const t=ext?body:tri,x=ext?current:now;
      const inside=sample(now,now,3*i,x,x,3*t[3*j],3*t[3*j+1],3*t[3*j+2],1,candidate);
      if(inside!==1)continue;
      const remaining=thickness-side[id]*candidate[3];
      if(remaining>penetration[i])penetration[i]=remaining;
      if(remaining>report.maxResidual)report.maxResidual=remaining;
    }
    phase=(phase+1)%stride;
    return report;
  }
  return {surface,report,penetration,updateBody,reset};
}
