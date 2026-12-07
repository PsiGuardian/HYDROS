// Exact accumulation of finite binary64 inputs, in units of 2^-1074.
// Products/divisions performed before encoding are NOT made exact by the sum.
// Shared integer reduction for exact residual ratios.
export function residualGcd(a,b){
 if(typeof a!=='bigint'||typeof b!=='bigint')throw RangeError('HYDROS RESIDUUM: integer gcd');
 if(a<0n)a=-a;if(b<0n)b=-b;while(b){const r=a%b;a=b;b=r;}return a;
}
// Integer quotient retains the exact remainder for an explicit rounding decision.
export function residualQuotient(numerator,denominator){
 if(typeof numerator!=='bigint'||typeof denominator!=='bigint'||denominator<=0n)throw RangeError('HYDROS RESIDUUM: integer quotient');
 const quotient=numerator/denominator;return {quotient,remainder:numerator-quotient*denominator,denominator};
}
const buffer=new DataView(new ArrayBuffer(8));
export function binary64Ticks(x){
 if(typeof x!=='number'||!Number.isFinite(x))throw RangeError('HYDROS RESIDUUM: finite binary64 required');
 buffer.setFloat64(0,x);const w=buffer.getBigUint64(0),e=(w>>52n)&2047n;
 const m=(w&((1n<<52n)-1n))+(e?1n<<52n:0n),q=m<<(e?e-1n:0n);
 return w>>63n?-q:q;
}
// Nearest-even binary64 projection, including subnormals and overflow refusal.
export function ticksBinary64(q){
 if(typeof q!=='bigint')throw RangeError('HYDROS RESIDUUM: integer ticks required');
 const negative=q<0n;let a=negative?-q:q;
 if(a===0n)return 0;
 // Hexadecimal length plus the leading nibble gives the exact bit length.
 const hex=a.toString(16),bits=4*(hex.length-1)+32-Math.clz32(parseInt(hex[0],16));
 let shift=Math.max(0,bits-53);
 if(shift){const s=BigInt(shift),high=a>>s,rem=a-(high<<s),half=1n<<(s-1n);a=high+(rem>half||(rem===half&&(high&1n)!==0n)?1n:0n);}
 const value=Number(a)*2**(shift-1074);
 if(!Number.isFinite(value))throw RangeError('HYDROS RESIDUUM: projection overflow');
 return negative?-value:value;
}
/** Immutable exact sum of binary64 contributions; width supports vectors/tensors. */
export class HydrosResidualSum {
 #ticks;
 constructor(values){if(!Array.isArray(values)||!values.length||values.length>64)throw RangeError('HYDROS RESIDUUM: width');this.#ticks=Array.from(values,binary64Ticks);}
 add(values){if(!Array.isArray(values)||values.length!==this.#ticks.length)throw RangeError('HYDROS RESIDUUM: width');const delta=Array.from(values,binary64Ticks);const next=new HydrosResidualSum(Array(delta.length).fill(0));next.#ticks=this.#ticks.map((x,i)=>x+delta[i]);return next;}
 exactTicks(){return this.#ticks.slice();}
 report(){const rounded=this.#ticks.map(ticksBinary64);return {rounded,residualTicks:this.#ticks.map((q,i)=>(q-binary64Ticks(rounded[i])).toString())};}
}

const safeIntegerTicks=BigInt(Number.MAX_SAFE_INTEGER);
/** Compile a positive ratio once. The denominator remains available for an
 * exact remainder; a dyadic denominator has a division-free path. */
export function prepareResidualRatio(numerator,denominator){
 if(typeof numerator!=='bigint'||typeof denominator!=='bigint'||numerator<=0n||denominator<=0n)throw RangeError('HYDROS RESIDUUM: positive ratio');
 const d=residualGcd(numerator,denominator);numerator/=d;denominator/=d;
 const shift=(denominator&(denominator-1n))===0n?BigInt(denominator.toString(2).length-1):null;
 return Object.freeze({numerator,denominator,shift});
}
/** Nonnegative tick magnitude. Number arithmetic is used only for safe integer
 * operands and a checked exact product; all other paths retain integer precision.
 * Returns the same quotient/remainder as the generic reference. */
export function applyResidualRatio(value,ratio){
 if(typeof value!=='bigint'||value<0n)throw RangeError('HYDROS RESIDUUM: nonnegative ticks');
 const {numerator,denominator,shift}=ratio;
 const n=numerator===1n?value:value*numerator;
 if(n<=safeIntegerTicks&&denominator<=safeIntegerTicks){
  const a=Number(n),b=Number(denominator);let q=Math.floor(a/b),p=q*b;
  // Binary64 division may round to the next integer. Verify the product
  // before accepting it; the corrected product and remainder are exact.
  if(Number.isSafeInteger(p)){
   if(p>a){q--;p=q*b;}
   const r=a-p;
   if(Number.isSafeInteger(p)&&r>=0&&r<b)return {quotient:BigInt(q),remainder:BigInt(r),denominator,path:'float64'};
  }
 }
 if(shift!==null){const quotient=n>>shift;return {quotient,remainder:n-(quotient<<shift),denominator,path:'dyadic'};}
 return {...residualQuotient(n,denominator),path:'integer'};
}

// Internal lossless storage codec. A packed integer contains a signed odd
// mantissa and a 16-bit binary exponent. Zero is canonical; the supported
// exponents cover all finite binary64 tick inputs and compiled edge ratios.
const exponentMask=65535n;
export function packResidualInteger(q){
 if(typeof q!=='bigint')throw RangeError('HYDROS RESIDUUM: integer packing');
 if(q===0n)return 0n;
 const a=q<0n?-q:q,low=a&-a;
 const h=low.toString(16),shift=4*(h.length-1)+31-Math.clz32(parseInt(h[0],16));
 if(shift>65535)throw RangeError('HYDROS RESIDUUM: packed exponent range');
 const packed=((a>>BigInt(shift))<<16n)|BigInt(shift);
 return q<0n?-packed:packed;
}
export function unpackResidualInteger(packed){
 if(typeof packed!=='bigint')throw RangeError('HYDROS RESIDUUM: packed integer');
 const a=packed<0n?-packed:packed,q=(a>>16n)<<(a&exponentMask);
 return packed<0n?-q:q;
}
/** Positive mass storage: Number only for a proved exact projection;
 * otherwise a positive raw tick integer, or negative packed mantissa/exponent.
 * Packing is avoided if its exponent field would cost more than it saves. */
// Midpoint between the maximum finite binary64 and its overflowing successor.
const massProjectionLimit=binary64Ticks(Number.MAX_VALUE)+(1n<<2044n);
export function compactResidualTicks(q,projection){
 if(typeof q!=='bigint'||q<0n)throw RangeError('HYDROS RESIDUUM: nonnegative mass ticks');
 if(q>=massProjectionLimit)throw RangeError('HYDROS RESIDUUM: projection overflow');
 if(projection!==undefined){
  if(binary64Ticks(projection)===q)return projection;
  return (q&exponentMask)!==0n?q:-packResidualInteger(q);
 }
 // A small integer is exactly representable in tick units. For a dense
 // integer beyond 69 bits, fewer than 16 trailing zeros cannot possibly
 // leave a 53-bit significand. Neither case needs a rounded projection.
 if(q<=safeIntegerTicks)return Number(q)*Number.MIN_VALUE;
 if((q&exponentMask)!==0n){
  if(q>=(1n<<69n))return q;
  const rounded=ticksBinary64(q);return binary64Ticks(rounded)===q?rounded:q;
 }
 const packed=packResidualInteger(q),mantissa=packed>>16n;
 if(mantissa<=safeIntegerTicks)return Number(mantissa)*2**(Number(packed&exponentMask)-1074);
 return -packed;
}
export function expandResidualTicks(value){
 return typeof value==='number'?binary64Ticks(value):value<0n?unpackResidualInteger(-value):value;
}

/** OPERATIO: transient dyadics in tick units, not an additional mass state.
 * Raw dense integers may retain exponent zero to avoid a normalization scan.
 * Negative packed mass values are storage tags, not signed quantities. */
export function residualStorageDyadic(value){
 if(typeof value==='number'){
  if(!Number.isFinite(value)||value<0)throw RangeError('HYDROS RESIDUUM: mass storage');
  buffer.setFloat64(0,value);const w=buffer.getBigUint64(0),e=(w>>52n)&2047n;
  return {mantissa:(w&((1n<<52n)-1n))+(e?1n<<52n:0n),exponent:e?e-1n:0n};
 }
 if(typeof value!=='bigint')throw RangeError('HYDROS RESIDUUM: mass storage');
 return value<0n?{mantissa:(-value)>>16n,exponent:(-value)&exponentMask}:{mantissa:value,exponent:0n};
}
export function residualDyadicNormalize(mantissa,exponent=0n){
 if(typeof mantissa!=='bigint'||typeof exponent!=='bigint'||exponent<0n)throw RangeError('HYDROS RESIDUUM: tick dyadic');
 if(mantissa===0n)return {mantissa:0n,exponent:0n};
 const a=mantissa<0n?-mantissa:mantissa,low=a&-a;
 const h=low.toString(16),shift=BigInt(4*(h.length-1)+31-Math.clz32(parseInt(h[0],16)));
 return {mantissa:mantissa>>shift,exponent:exponent+shift};
}
export function residualDyadicAdd(a,b){
 if(a.mantissa===0n)return {...b};if(b.mantissa===0n)return {...a};
 if(a.exponent<=b.exponent)return {mantissa:a.mantissa+(b.mantissa<<(b.exponent-a.exponent)),exponent:a.exponent};
 return {mantissa:(a.mantissa<<(a.exponent-b.exponent))+b.mantissa,exponent:b.exponent};
}
export function residualDyadicSubtract(a,b){return residualDyadicAdd(a,{mantissa:-b.mantissa,exponent:b.exponent});}
export function residualDyadicMultiply(a,b){return {mantissa:a.mantissa*b.mantissa,exponent:a.exponent+b.exponent};}
export function residualDyadicCompare(a,b){const {mantissa:m}=residualDyadicSubtract(a,b);return m<0n?-1:m>0n?1:0;}
/** Compute a weighted gradient at a common exponent rather than expanding both
 * masses to the global 2^-1074 kg lattice. The transient result may be signed. */
export function residualDyadicGradient(a,b,left,right){
 return residualDyadicSubtract({mantissa:a.mantissa*left,exponent:a.exponent},{mantissa:b.mantissa*right,exponent:b.exponent});
}
/** Exact quotient and remainder in the SAME denominator as applyResidualRatio.
 * For dyadic ratios avoid materializing the full shifted numerator. */
export function applyResidualDyadicRatio(value,ratio){
 const {mantissa,exponent}=value,{numerator,denominator,shift}=ratio;
 if(mantissa<0n||exponent<0n)throw RangeError('HYDROS RESIDUUM: nonnegative dyadic');
 if(exponent===0n||shift===null)return applyResidualRatio(mantissa<<exponent,ratio);
 const n=numerator===1n?mantissa:mantissa*numerator;
 // Preserve historical path counters for small integer arithmetic.
 if(n<=(safeIntegerTicks>>exponent))return applyResidualRatio(mantissa<<exponent,ratio);
 if(exponent>=shift)return {quotient:n<<(exponent-shift),remainder:0n,denominator,path:'dyadic'};
 const s=shift-exponent,quotient=n>>s;
 return {quotient,remainder:(n-(quotient<<s))<<exponent,denominator,path:'dyadic'};
}

/** A finite exact binary64 sum, or null when a residual would be lost.
 * TwoSum is error-free in binary64 round-to-nearest with finite sum. */
export function exactResidualFloatSum(a,b){
 const s=a+b;if(!Number.isFinite(s))return null;
 const z=s-a;return (a-(s-z))+(b-z)===0?s:null;
}
/** Signed request codec: even values are raw, odd values are packed.
 * Avoid expanding dense numerators by a full exponent field. */
export function compactResidualRequest(n){
 if(typeof n!=='bigint')throw RangeError('HYDROS RESIDUUM: request');
 return n!==0n&&(n&exponentMask)===0n?(packResidualInteger(n)<<1n)|1n:n<<1n;
}
export function expandResidualRequest(n){return (n&1n)!==0n?unpackResidualInteger(n>>1n):n>>1n;}
