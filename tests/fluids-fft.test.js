import {test} from 'node:test';
import assert from 'node:assert/strict';
import {fftLine} from '../fluids-fft.js';
// Historical butterfly order is a test oracle only, not a second production path.
function reference(r,i,offset,stride,n,inverse){
 for(let j=1,k=0;j<n;j++){let bit=n>>1;for(;k&bit;bit>>=1)k^=bit;k^=bit;if(j<k){const a=offset+j*stride,b=offset+k*stride;[r[a],r[b]]=[r[b],r[a]];[i[a],i[b]]=[i[b],i[a]]}}
 for(let len=2;len<=n;len*=2){const angle=(inverse?2:-2)*Math.PI/len,cr=Math.cos(angle),ci=Math.sin(angle);for(let start=0;start<n;start+=len){let wr=1,wi=0;for(let j=0;j<len/2;j++){const a=offset+(start+j)*stride,b=a+len/2*stride;const tr=wr*r[b]-wi*i[b],ti=wr*i[b]+wi*r[b],ar=r[a],ai=i[a];r[a]=ar+tr;i[a]=ai+ti;r[b]=ar-tr;i[b]=ai-ti;[wr,wi]=[wr*cr-wi*ci,wr*ci+wi*cr]}}}
 if(inverse)for(let j=0;j<n;j++){r[offset+j*stride]/=n;i[offset+j*stride]/=n}
}
test('PARSIMONIA: twiddle reuse preserves historical arithmetic, strided lines and surrounding values',()=>{
 for(const n of [4,8,16,32,64,128])for(const stride of [1,2,7])for(const inv of [false,true]){const r=Float64Array.from({length:3+n*stride},(_,k)=>Math.sin(k*1.2345)),i=r.map((_,k)=>Math.cos(k*7.36)),r2=r.slice(),i2=i.slice();reference(r,i,2,stride,n,inv);fftLine(r2,i2,2,stride,n,inv);assert.deepEqual(r2,r);assert.deepEqual(i2,i)}
});
