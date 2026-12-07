import test from 'node:test';
import assert from 'node:assert/strict';
import {binary64Ticks as encode,ticksBinary64 as decode} from '../residuum.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {HydrosResidualPopulation as P,createResidualBasisPool} from '../fluids-residuum.js';
// Prior bit-length implementation, retained only as a differential test oracle.
function reference(q){const negative=q<0n;let a=negative?-q:q;if(!a)return 0;const shift=Math.max(0,a.toString(2).length-53);if(shift){const s=BigInt(shift),high=a>>s,rem=a-(high<<s),half=1n<<(s-1n);a=high+(rem>half||(rem===half&&(high&1n)!==0n)?1n:0n);}const x=Number(a)*2**(shift-1074);if(!Number.isFinite(x))throw RangeError('overflow');return negative?-x:x;}
test('COMPENSATIO III: exact projection agrees for every bit length, ties and overflow',()=>{
 for(let k=0;k<=2100;k++){const a=1n<<BigInt(k),h=k>53?1n<<BigInt(k-53):1n;for(const q of [a-1n,a,a+1n,a+h-1n,a+h,a+h+1n,2n*a-1n])for(const x of [q,-q]){let expected;try{expected=reference(x);}catch{assert.throws(()=>decode(x),RangeError);continue;}assert.equal(decode(x),expected);}}
});
test('COMPENSATIO III: single/multiple storage transitions preserve ordered weights',()=>{
 const pool=createResidualBasisPool(),a=P.fromMoments(M.fromUniform(1,1,[1,0,0]),pool),b=P.fromMoments(M.fromUniform(1,1,[2,0,0]),pool),c=P.fromMoments(M.fromUniform(1,2,[1,0,0]),pool);
 const aw=[...a.weights()][0][0],bw=[...b.weights()][0][0];const x=a.merge(c);assert.equal(x.basisCount,1);assert.deepEqual([...x.weights()],[[aw,encode(3)]]);assert.equal(x.report().massKg,3);const y=x.merge(b);assert.deepEqual([...y.weights()],[[aw,encode(3)],[bw,encode(1)]]);
 const [l,r]=y.split(1n);assert.equal(r.basisCount,1);assert.deepEqual([...r.weights()],[[bw,1n]]);assert.deepEqual([...l.merge(r).weights()],[...y.weights()]);assert.equal(l.massTicks+r.massTicks,y.massTicks);
 const view=x.weights();view.clear();assert.equal(x.basisCount,1);assert.equal(x.massTicks,encode(3));assert.deepEqual(x.split(x.massTicks),[null,x]);
});
test('COMPENSATIO III: single-basis merge overflow refuses without mutation',()=>{
 const pool=createResidualBasisPool(),a=P.fromMoments(M.fromUniform(1,Number.MAX_VALUE,[0,0,0]),pool),b=P.fromMoments(M.fromUniform(1,Number.MAX_VALUE,[0,0,0]),pool);
 assert.throws(()=>a.merge(b),RangeError);assert.equal(a.massTicks,encode(Number.MAX_VALUE));assert.equal(b.massTicks,a.massTicks);
});
