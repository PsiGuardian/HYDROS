// Exact accumulation of finite binary64 inputs, in units of 2^-1074.
// Products/divisions performed before encoding are NOT made exact by this module.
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
