// Private, transaction-local numerical representation; native snapshots remain authoritative.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS NUCLEUS: '+m)};
const V=(x=0,y=0,z=0)=>[x,y,z],add=(a,b)=>V(a[0]+b[0],a[1]+b[1],a[2]+b[2]),sub=(a,b)=>V(a[0]-b[0],a[1]-b[1],a[2]-b[2]),mul=(a,k)=>V(a[0]*k,a[1]*k,a[2]*k),dot=(a,b)=>(a[0]*b[0]+a[1]*b[1])+a[2]*b[2],cross=(a,b)=>V(a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]);
const norm=a=>Math.sqrt(dot(a,a)),clamp=(a,c)=>{const l=norm(a);return l>c?mul(a,c/l):a;};
const ax=[V(1,0,0),V(0,1,0),V(0,0,1)],transpose=a=>ax.map((_,i)=>a.map(v=>v[i]));
const ROW=43,LANES=16;
const load=(a,i)=>V(a[i],a[i+1],a[i+2]),mat=(a,i,v)=>V(dot(load(a,i),v),dot(load(a,i+3),v),dot(load(a,i+6),v));
// Compile 3x12 point Jacobian response J M^-1 J^T and angular 3x3 response.
// The geometry and tensor are fixed only during the native iteration phase.
export function packNativeConstraints(bodies,contacts,joints,inverseI,workspace=null,mode=null,grips=[],angularGrips=[],equilibrium=false){
 const n=bodies.length,m=contacts.length+grips.length+angularGrips.length+joints.length;req(n>0&&n<=2048&&m<=100000,'packed capacity');
 const sn=n*LANES,rn=m*ROW,bn=equilibrium?m*8:0;
 let state,rows,direct=null,bias=null;
 if(workspace&&mode==='nucleus-parallel'&&parallelAllocator){({state,rows}=parallelAllocator(sn,rn));workspace.samples++;}
 else if(workspace){
  const x=native.get(mode);
  if(x){const start=Math.ceil(x.__heap_base.value/8)*8,rowStart=start+sn*8,biasStart=rowStart+rn*8,end=biasStart+bn*8;
   req(end<=128*1024*1024,'wasm memory cap');
   if(end>x.memory.buffer.byteLength)x.memory.grow(Math.ceil((end-x.memory.buffer.byteLength)/65536));
   state=new Float64Array(x.memory.buffer,start,sn);rows=new Float64Array(x.memory.buffer,rowStart,rn);direct={x,start,rowStart,biasStart};if(equilibrium){bias=new Float64Array(x.memory.buffer,biasStart,bn);bias.fill(0);}
  }else{
   const alloc=n=>mode==='nucleus-parallel'&&typeof SharedArrayBuffer!=='undefined'?new Float64Array(new SharedArrayBuffer(n*8)):new Float64Array(n);
   if(!workspace.state||workspace.state.length<sn){workspace.state=alloc(sn);workspace.allocations++;}
   if(!workspace.rows||workspace.rows.length<rn){workspace.rows=alloc(rn);workspace.allocations++;}
   state=workspace.state.subarray(0,sn);rows=workspace.rows.subarray(0,rn);
  }
  workspace.samples++;if(direct)workspace.directBytes+=state.byteLength+rows.byteLength;
 }else{state=new Float64Array(sn);rows=new Float64Array(rn);}
 if(equilibrium&&!bias)bias=mode==='nucleus-parallel'&&typeof SharedArrayBuffer!=='undefined'&&state.buffer instanceof SharedArrayBuffer&&rows.buffer instanceof SharedArrayBuffer?new Float64Array(new SharedArrayBuffer(bn*8)):new Float64Array(bn);
 const tensors=bodies.map((b,i)=>{
  const t=transpose(ax.map(x=>inverseI(b,x))),im=b.fixed?0:1/b.massKg;
  [ ...b.velocityMps,...b.angularMomentum,im,...t.flat()].forEach((x,k)=>state[k*n+i]=x);
  return t;
 });
 const applyI=(i,x)=>tensors[i].map(a=>dot(a,x));
 const compile=(c,k,kind)=>{
  const i=c.i,j=kind===0||kind>=4?c.j:c.k,base=k*ROW,norm=c.normal??c.n??V(),a=c.ra??V(),b=c.rb??V();
  const K=transpose(ax.map(u=>add(mul(u,state[6*n+i]+state[6*n+j]),add(cross(applyI(i,cross(a,u)),a),cross(applyI(j,cross(b,u)),b)))));
  const A=tensors[i].map((r,l)=>add(r,tensors[j][l]));
  rows.set([i,j,kind,...a,...b,...norm,c.target??0,c.mu??0,kind===4?c.limit:c.linCap??0,kind===5?c.limit:c.angCap??0,kind===2||kind===3?Math.min(0,(c.j.min-c.q)/c.h):0,kind===2||kind===3?Math.max(0,(c.j.max-c.q)/c.h):0,kind===0?c.jn:c.stop??0,...(kind===0?c.jt:kind===4?c.lambda:c.lin??V()),...(kind===5?c.lambda:c.ang??V()),...K.flat(),...A.flat()],base);if(c.bias)bias.set([...c.bias.linear,...c.bias.angular,0,0],k*8);
 };
 contacts.forEach((c,k)=>compile(c,k,0));grips.forEach((c,k)=>compile(c,k+contacts.length,4));angularGrips.forEach((c,k)=>compile(c,k+contacts.length+grips.length,5));joints.forEach((c,k)=>compile(c,k+contacts.length+grips.length+angularGrips.length,{ball:1,hinge:2,slider:3}[c.j.kind]));
 req(state.every(Number.isFinite)&&rows.every(Number.isFinite),'finite packed coefficients');
 return {n,m,state,rows,direct,bias,cachedEnergy:!!equilibrium?.cacheKinetic};
}
function solveJS(p,iterations,block=false,indices=null){
 const {n,m,state:s,rows:r,bias}=p,get=(i,k)=>V(s[k*n+i],s[(k+1)*n+i],s[(k+2)*n+i]),set=(i,k,a)=>{s[k*n+i]=a[0];s[(k+1)*n+i]=a[1];s[(k+2)*n+i]=a[2];},inv=(i,a)=>V(dot(get(i,7),a),dot(get(i,10),a),dot(get(i,13),a)),omega=i=>inv(i,get(i,3));
 const rel=(i,j,a,b)=>sub(add(get(j,0),cross(omega(j),b)),add(get(i,0),cross(omega(i),a)));
 const impulse=(i,a,x)=>{const im=s[6*n+i];if(im){set(i,0,add(get(i,0),mul(x,im)));set(i,3,add(get(i,3),cross(a,x)));}};
 const linear=(i,j,a,b,x)=>{impulse(i,a,mul(x,-1));impulse(j,b,x);},angular=(i,j,x)=>{if(s[6*n+i])set(i,3,sub(get(i,3),x));if(s[6*n+j])set(j,3,add(get(j,3),x));};
 const mass=(k,u)=>dot(u,mat(r,k,u));
 const energy=i=>s[6*n+i]===0?0:.5*dot(get(i,0),get(i,0))/s[6*n+i]+.5*dot(get(i,3),omega(i));
 // Small SPD projected block solve by conjugate gradients in the constrained
 // subspace (dimension at most 3). Falls back on directional iteration if ill-conditioned.
 function correction(k,v,n){
  const proj=x=>n?sub(x,mul(n,dot(x,n))):x;
  if(block){let x=V(),res=proj(v),d=res,rr=dot(res,res),initial=rr,valid=true;
   for(let j=0;j<3&&rr>initial*1e-24;j++){const q=proj(mat(r,k,d)),den=dot(d,q);if(!(den>0)){valid=false;break;}const alpha=rr/den;x=add(x,mul(d,alpha));res=sub(res,mul(q,alpha));const next=dot(res,res);d=add(res,mul(d,next/rr));rr=next;}
   if(valid&&rr<=initial*1e-12&&x.every(Number.isFinite))return x;
  }
  const speed=norm(v),u=mul(v,1/speed),den=mass(k,u);req(den>0,'positive effective mass');return mul(u,speed/den);
 }
 function solveRow(row){
  const k=row*ROW,i=r[k],j=r[k+1],kind=r[k+2],a=load(r,k+3),b=load(r,k+6),u=load(r,k+9),K=k+25,A=k+34;
  let v=rel(i,j,a,b),lin=load(r,k+19),ang=load(r,k+22);
  if(kind===0){const d=mass(K,u);req(d>0,'positive normal mass');const next=Math.max(0,r[k+18]+(r[k+12]-dot(v,u))/d);linear(i,j,a,b,mul(u,next-r[k+18]));r[k+18]=next;
   v=rel(i,j,a,b);const t=sub(v,mul(u,dot(v,u))),speed=norm(t);let jt=lin;if(speed>1e-14){const q=mul(t,1/speed),d=mass(K,q);req(d>0,'positive tangent mass');jt=sub(jt,mul(q,speed/d));}jt=clamp(jt,r[k+13]*next);linear(i,j,a,b,sub(jt,lin));r.set(jt,k+19);return;}
  if(kind===4){const speed=norm(v);if(speed>1e-14){const q=mul(v,1/speed),den=mass(K,q);req(den>0,'positive grip mass');let next=sub(lin,mul(q,speed/den));if(norm(next)>r[k+14]){next=clamp(next,r[k+14]);r[k+13]=1;}const before=energy(i)+energy(j);linear(i,j,a,b,sub(next,lin));r[k+12]+=energy(i)+energy(j)-before;r.set(next,k+19);}return;}
  if(kind===5){const w=sub(omega(j),omega(i)),v=sub(w,mul(u,dot(w,u))),speed=norm(v);if(speed>=1e-14){const q=mul(v,1/speed),den=mass(A,q);if(den>0){const next=clamp(sub(ang,mul(q,speed/den)),r[k+15]);angular(i,j,sub(next,ang));r.set(next,k+22);}}return;}
  if(kind===3)v=sub(v,mul(u,dot(v,u)));
  if(bias)v=sub(v,load(bias,row*8));
  if(norm(v)>1e-14){const next=clamp(sub(lin,correction(K,v,kind===3?u:null)),Math.max(0,r[k+14]-(kind===3?Math.abs(r[k+18]):0)));linear(i,j,a,b,sub(next,lin));lin=next;r.set(lin,k+19);}
  if(kind===1)return;
  let w=sub(omega(j),omega(i));if(kind===2)w=sub(w,mul(u,dot(w,u)));
  if(bias)w=sub(w,load(bias,row*8+3));
  if(norm(w)>1e-14){const next=clamp(sub(ang,correction(A,w,kind===2?u:null)),Math.max(0,r[k+15]-(kind===2?Math.abs(r[k+18]):0)));angular(i,j,sub(next,ang));ang=next;r.set(ang,k+22);}
  const rate=dot(kind===2?sub(omega(j),omega(i)):rel(i,j,a,b),u),target=Math.max(r[k+16],Math.min(r[k+17],rate)),d=mass(kind===2?A:K,u);
  if(d>0){const cap=Math.max(0,kind===2?r[k+15]-norm(ang):r[k+14]-norm(lin)),next=Math.max(-cap,Math.min(cap,r[k+18]+(target-rate)/d)),dj=mul(u,next-r[k+18]);if(kind===2)angular(i,j,dj);else linear(i,j,a,b,dj);r[k+18]=next;}
 }
 const cache=p.cachedEnergy?new Float64Array(n):null,valid=cache?new Uint8Array(n):null;
 const cached=i=>{if(!valid[i]){cache[i]=energy(i);valid[i]=1;}return cache[i];};
 for(let it=0;it<iterations;it++)for(let q=0;q<(indices?.length??m);q++){const row=indices?indices[q]:q,k=row*ROW,kind=r[k+2],i=r[k],j=r[k+1],funded=bias&&kind>=1&&kind<=3,before=funded?(cache?cached(i)+cached(j):energy(i)+energy(j)):0;solveRow(row);if(cache)valid[i]=valid[j]=0;if(funded){const d=(cache?cached(i)+cached(j):energy(i)+energy(j))-before;bias[row*8+6]+=Math.max(0,d);bias[row*8+7]+=d;}}
}
// Explicitly installed trusted build from native/nucleus.c. Not downloaded by HYDROS.
// Worker entry: caller owns disjoint row/mobile sets; no concurrent full-buffer scan.
export function solveSharedNucleusRows(p,iterations,indices){
 req(p.state.buffer instanceof SharedArrayBuffer&&p.rows.buffer instanceof SharedArrayBuffer&&(!p.bias||p.bias.buffer instanceof SharedArrayBuffer)&&Number.isInteger(iterations)&&iterations>=1&&iterations<=64&&Array.isArray(indices)&&new Set(indices).size===indices.length&&indices.every(i=>Number.isInteger(i)&&i>=0&&i<p.m),'shared row task');solveJS(p,iterations,false,indices);
}
const native=new Map();let parallel=null,parallelAllocator=null;
// Trusted, explicitly installed execution backend; no browser dependency.
export function registerNucleusParallel(run,allocator=null){req(typeof run==='function'&&!parallel&&(allocator===null||typeof allocator==='function'),'parallel backend');parallel=run;parallelAllocator=allocator;return ()=>{if(parallel===run){parallel=null;parallelAllocator=null;}};}
export function installNucleusWasm(mode,bytes){
 req(['nucleus-wasm','nucleus-simd'].includes(mode)&&typeof WebAssembly!=='undefined','wasm mode');
 const x=new WebAssembly.Instance(new WebAssembly.Module(bytes),{}).exports;
 req(x.memory instanceof WebAssembly.Memory&&typeof x.solve==='function'&&Number.isInteger(x.__heap_base?.value),'wasm ABI');
 native.set(mode,x);
}
function equilibriumEntry(x,p){const f=p.cachedEnergy?x.solve_equilibrium_cached:x.solve_equilibrium;req(typeof f==='function','equilibrium ABI');return f;}
export function solvePackedConstraints(p,iterations,mode){
 req(Number.isInteger(iterations)&&iterations>=1&&iterations<=64,'iterations');
 let execution=null;
 if(mode==='nucleus-parallel'){req(parallel,'parallel backend not installed');execution=parallel(p,iterations);}
 else if(mode==='nucleus'||mode==='nucleus-block')solveJS(p,iterations,mode==='nucleus-block');
 else if(p.direct){const {x,start,rowStart}=p.direct;req(native.get(mode)===x&&(p.bias?(equilibriumEntry(x,p)(start,p.n,rowStart,p.m,iterations,p.direct.biasStart)===0):x.solve(start,p.n,rowStart,p.m,iterations)===0),'native kernel refused');}
 else{const x=native.get(mode);req(x,'trusted wasm kernel not installed');const start=Math.ceil(x.__heap_base.value/8)*8,rowStart=start+p.state.byteLength,biasStart=rowStart+p.rows.byteLength,end=biasStart+(p.bias?.byteLength??0);
  req(end<=128*1024*1024,'wasm memory cap');if(end>x.memory.buffer.byteLength)x.memory.grow(Math.ceil((end-x.memory.buffer.byteLength)/65536));
  const s=new Float64Array(x.memory.buffer,start,p.state.length),r=new Float64Array(x.memory.buffer,rowStart,p.rows.length);s.set(p.state);r.set(p.rows);
  if(p.bias){const bias=new Float64Array(x.memory.buffer,biasStart,p.bias.length);bias.set(p.bias);req(equilibriumEntry(x,p)(start,p.n,rowStart,p.m,iterations,biasStart)===0,'equilibrium kernel refused');p.bias.set(bias);}else req(x.solve(start,p.n,rowStart,p.m,iterations)===0,'native kernel refused');p.state.set(s);p.rows.set(r);
 }
 req(p.state.every(Number.isFinite)&&p.rows.every(Number.isFinite)&&(!p.bias||p.bias.every((x,i)=>Number.isFinite(x)&&(i%8!==6||x>=0))),'nonfinite kernel output or invalid equilibrium debit');return execution;
}
export function packedGripAvailable(mode){return mode==='nucleus'||mode==='nucleus-block'||native.get(mode)?.grip_abi?.()===1;}
export function unpackNativeConstraints(p,bodies,contacts,joints,grips=[],angularGrips=[],gripStats=null){
 const {n,state:s,rows:r}=p;
 for(let i=0;i<n;i++)if(!bodies[i].fixed)bodies[i]={...bodies[i],velocityMps:[s[i],s[n+i],s[2*n+i]],angularMomentum:[s[3*n+i],s[4*n+i],s[5*n+i]]};
 for(let k=0;k<p.m;k++){const base=k*ROW,kind=r[base+2],lin=load(r,base+19),ang=load(r,base+22),stop=r[base+18],within=(v,c)=>v<=c+1e-10*Math.max(1,c);
  if(kind===0){const c=contacts[k];req(stop>=0&&within(norm(lin),c.mu*stop),'contact impulse cap');c.jn=stop;c.jt=lin;}
  else if(kind===4){const c=grips[k-contacts.length];req(within(norm(lin),c.limit)&&[0,1].includes(r[base+13]),'grip impulse cap');c.lambda=lin;c.saturated=r[base+13]===1;gripStats.get(c.g.id).impulseEnergyChangeJ+=r[base+12];}
  else if(kind===5){const c=angularGrips[k-contacts.length-grips.length];req(within(norm(ang),c.limit),'angular grip impulse cap');c.lambda=ang;}
  else{const c=joints[k-contacts.length-grips.length-angularGrips.length];req(within(norm(lin)+(kind===3?Math.abs(stop):0),c.linCap)&&within(norm(ang)+(kind===2?Math.abs(stop):0),c.angCap),'joint impulse cap');c.lin=lin;c.ang=ang;c.stop=stop;if(c.bias){c.bias.positiveJ=p.bias[k*8+6];c.bias.signedJ=p.bias[k*8+7];}}
 }
}

// Optional compiled scan; exact JS preparation and native lexicographic sort.
// Memory is temporary and never overlaps live packed constraint views.
export function scanNativeAabbs(items,bodies,mode,cap=100000){
 const x=native.get(mode);if(!x||typeof x.sweep_pairs!=='function')return null;
 const n=items.length,start=Math.ceil(x.__heap_base.value/8)*8,outStart=start+n*64,limit=Math.min(cap,n*(n-1)/2),workStart=outStart+limit*8,end=workStart+4;
 req(end<=128*1024*1024,'wasm sweep memory cap');if(end>x.memory.buffer.byteLength)x.memory.grow(Math.ceil((end-x.memory.buffer.byteLength)/65536));
 const a=new Float64Array(x.memory.buffer,start,n*8);
 for(let i=0;i<n;i++){const t=items[i];a.set([t.i,bodies[t.i].fixed?1:0,...t.lo,...t.hi],i*8);}
 const count=x.sweep_pairs(start,n,outStart,limit,workStart);req(Number.isInteger(count)&&count>=0&&count<=limit,'pair cap');
 const out=new Uint32Array(x.memory.buffer,outStart,count*2),pairs=[];
 for(let i=0;i<count;i++){const a=out[2*i],b=out[2*i+1];req(a<b&&b<n,'sweep pair indices');pairs.push([a,b]);}
 return {pairs:pairs.sort((a,b)=>a[0]-b[0]||a[1]-b[1]),work:new Uint32Array(x.memory.buffer,workStart,1)[0]};
}

export function nativeFlightAvailable(mode){return typeof native.get(mode)?.flight_batch==='function';}
export function advanceNativeFlight(entries,h,g,mode){
 const x=native.get(mode);req(typeof x?.flight_batch==='function','flight kernel unavailable');
 const n=entries.length,start=Math.ceil(x.__heap_base.value/8)*8,end=start+14*n*8;
 req(end<=128*1024*1024,'wasm flight memory cap');if(end>x.memory.buffer.byteLength)x.memory.grow(Math.ceil((end-x.memory.buffer.byteLength)/65536));
 const rows=new Float64Array(x.memory.buffer,start,14*n);
 for(let i=0;i<n;i++){const {body,delta}=entries[i];rows.set([...body.positionM,...body.velocityMps,...body.orientation,...delta],14*i);}
 x.flight_batch(start,n,h,.5*h**2,...g);
 req(rows.every(Number.isFinite),'nonfinite flight');
 return entries.map((_,i)=>({positionM:Array.from(rows.subarray(14*i,14*i+3)),velocityMps:Array.from(rows.subarray(14*i+3,14*i+6)),orientation:Array.from(rows.subarray(14*i+6,14*i+10))}));
}

// Serial geometry scratch is used only before/after an iterative packed solve.
function geometryScratch(mode,name,length){
 const x=native.get(mode);if(typeof x?.[name]!=='function')return null;
 const start=Math.ceil(x.__heap_base.value/8)*8,end=start+length*8;req(end<=128*1024*1024,'geometry memory cap');
 if(end>x.memory.buffer.byteLength)x.memory.grow(Math.ceil((end-x.memory.buffer.byteLength)/65536));
 return {x,start,data:new Float64Array(x.memory.buffer,start,length)};
}
export function continuumBoxSat(mode,d,aa,bb,ha,hb,candidates,separating){
 const q=geometryScratch(mode,'box_sat',76);if(!q)return null;
 req(candidates.length>0&&candidates.length<=15,'SAT candidates');
 q.data.set([...d,...aa.flat(),...bb.flat(),...ha,...hb,...candidates.flat()]);
 const status=q.x.box_sat(q.start,candidates.length,separating?1:0);req(status===0||status===1,'SAT result');
 if(!status)return {hit:false};
 req(Number.isFinite(q.data[72]),'SAT finite');return {hit:true,value:q.data[72],normal:Array.from(q.data.subarray(73,76))};
}
export function continuumClipFace(mode,poly,planes,face,n){
 const q=geometryScratch(mode,'clip_face',98);if(!q)return null;
 q.data.set([...poly.flat(),...planes.flat(),...face,...n]);
 const count=q.x.clip_face(q.start);req(Number.isInteger(count)&&count>=0&&count<=16,'clip capacity');
 const out=[];for(let i=0;i<count;i++){const a=34+4*i,pointM=Array.from(q.data.subarray(a,a+3)),depthM=q.data[a+3];req(pointM.every(Number.isFinite)&&Number.isFinite(depthM)&&depthM>=0,'clip output');out.push({pointM,depthM});}
 return out;
}
export function continuumProjectPair(mode,a,b,n,wa,wb,depth,slop){
 const q=geometryScratch(mode,'project_pair',9);if(!q)return null;
 q.data.set([...a,...b,...n]);q.x.project_pair(q.start,wa,wb,depth,slop);
 req(q.data.every(Number.isFinite),'projection output');return [Array.from(q.data.subarray(0,3)),Array.from(q.data.subarray(3,6))];
}

export function continuumBatchBoxSat(mode,entries){
 if(!entries.length)return [];
 const q=geometryScratch(mode,'box_sat_batch',78*entries.length);if(!q)return null;
 for(let i=0;i<entries.length;i++){const e=entries[i],at=78*i;req(e.candidates.length>0&&e.candidates.length<=15,'SAT candidates');q.data.set([...e.d,...e.aa.flat(),...e.bb.flat(),...e.ha,...e.hb,...e.candidates.flat()],at);q.data[at+76]=e.candidates.length;}
 q.x.box_sat_batch(q.start,entries.length);
 return entries.map((_,i)=>{const at=78*i,status=q.data[at+77];req(status===0||status===1,'batch SAT result');if(!status)return {hit:false};const value=q.data[at+72],normal=Array.from(q.data.subarray(at+73,at+76));req(Number.isFinite(value)&&normal.every(Number.isFinite),'finite SAT');return {hit:true,value,normal};});
}
