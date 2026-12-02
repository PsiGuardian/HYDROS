// Generic sampled geometry, no ontology of waves, cognition or energy.
export function radialBand({origin,inner,outer,range,direction=0,aperture=360},point){
 if(![origin?.x,origin?.z,point?.x,point?.z,inner,outer,range,direction,aperture].every(Number.isFinite)||inner<0||outer<inner||outer>range||range<=0||direction<0||direction>=360||aperture<=0||aperture>360)throw RangeError('Invalid radial band');
 const dx=point.x-origin.x,dz=point.z-origin.z,distance=Math.hypot(dx,dz);
 const angle=(Math.atan2(dx,-dz)*180/Math.PI+360)%360,offset=Math.abs(((angle-direction+540)%360)-180);
 const reached=distance<=outer&&(inner===0||distance>inner)&&(distance===0||offset<=aperture/2||aperture===360);
 return {reached,distance,attenuation:Math.max(0,1-distance/(2*range))};
}

// First contact on a linear segment with an expanding sector; normalized time.
export function sweptRadialContact(b,from,to,until=1){
 radialBand(b,from);radialBand(b,to);
 if(!Number.isFinite(until)||until<=0||until>1)throw RangeError('Invalid sweep interval');
 const {origin,inner,outer,range,direction=0,aperture=360}=b;
 const scale=Math.max(range,Math.abs(from.x-origin.x),Math.abs(from.z-origin.z),Math.abs(to.x-origin.x),Math.abs(to.z-origin.z));
 if(!Number.isFinite(scale))throw RangeError('Invalid sweep scale');
 const x=(from.x-origin.x)/scale,z=(from.z-origin.z)/scale,dx=(to.x-origin.x)/scale-x,dz=(to.z-origin.z)/scale-z,r=inner/scale,v=(outer-inner)/scale/until;
 const A=dx*dx+dz*dz-v*v,B=2*(x*dx+z*dz-r*v),C=x*x+z*z-r*r;
 const eps=64*Number.EPSILON*Math.max(Math.abs(A),Math.abs(B),Math.abs(C),Number.MIN_VALUE);
 let roots=[];
 if(Math.abs(A)<=eps){if(Math.abs(B)>eps)roots=[-C/B];else if(Math.abs(C)<=eps)roots=[0,until];}
 else {const D=B*B-4*A*C,margin=64*Number.EPSILON*(B*B+Math.abs(4*A*C));if(D>=-margin){const q=-.5*(B+(B<0?-1:1)*Math.sqrt(Math.max(0,D)));roots=q===0?[-B/(2*A)]:[q/A,C/q];}}
 for(const t0 of roots.sort((a,b)=>a-b)){
  if(!Number.isFinite(t0)||t0 < -1e-12||t0>until+1e-12)continue;
  const t=Math.max(0,Math.min(until,t0)),px=x+dx*t,pz=z+dz*t,distance=Math.min(outer,Math.max(inner,(r+v*t)*scale));
  const angle=(Math.atan2(px,-pz)*180/Math.PI+360)%360,offset=Math.abs(((angle-direction+540)%360)-180);
  if(distance!==0&&aperture!==360&&offset>aperture/2+1e-10)continue;
  return {reached:true,fraction:t,distance,point:{x:origin.x+px*scale,z:origin.z+pz*scale},attenuation:Math.max(0,1-distance/(2*range))};
 }
 return {reached:false};
}
// Planar segment length inside a declared axis-aligned rectangle.
export function segmentBoxLength(from,to,box){
 if(![from?.x,from?.z,to?.x,to?.z,box?.minX,box?.maxX,box?.minZ,box?.maxZ].every(Number.isFinite)||box.minX>box.maxX||box.minZ>box.maxZ)throw RangeError('Invalid segment box');
 let lo=0,hi=1;
 for(const [p,d,min,max] of [[from.x,to.x-from.x,box.minX,box.maxX],[from.z,to.z-from.z,box.minZ,box.maxZ]]){
  if(d===0){if(p<=min||p>=max)return 0;continue;}
  const a=(min-p)/d,b=(max-p)/d;lo=Math.max(lo,Math.min(a,b));hi=Math.min(hi,Math.max(a,b));if(hi<=lo)return 0;
 }
 return (hi-lo)*Math.hypot(to.x-from.x,to.z-from.z);
}
