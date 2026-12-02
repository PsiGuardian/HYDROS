// Self-contained f64 arithmetic kernel, with identical summation order.
const body=[0,68,0,0,0,0,0,0,0,0,32,0,32,3,162,160,32,1,32,4,162,160,32,2,32,5,162,160,11];
const bytes=new Uint8Array([0,97,115,109,1,0,0,0,1,11,1,96,6,124,124,124,124,124,124,1,124,3,2,1,0,7,8,1,4,100,111,116,51,0,0,10,body.length+2,1,body.length,...body]);
let wasmDot=null;
export function scalarDot3(a,b){return ((0+a[0]*b[0])+a[1]*b[1])+a[2]*b[2];}
export function wasmDot3Kernel(){
 if(!wasmDot){if(typeof WebAssembly==='undefined')throw RangeError('HYDROS COMPILER: WebAssembly unavailable');wasmDot=new WebAssembly.Instance(new WebAssembly.Module(bytes)).exports.dot3;}
 return wasmDot;
}
// Directional row J=[-n,-ra cross n,+n,+rb cross n]. Packed Float64 scratch.
export function packDirectionalJacobian(ra,rb,n){
 const x=[ra[1]*n[2]-ra[2]*n[1],ra[2]*n[0]-ra[0]*n[2],ra[0]*n[1]-ra[1]*n[0]],y=[rb[1]*n[2]-rb[2]*n[1],rb[2]*n[0]-rb[0]*n[2],rb[0]*n[1]-rb[1]*n[0]];
 return new Float64Array([-n[0],-n[1],-n[2],-x[0],-x[1],-x[2],n[0],n[1],n[2],y[0],y[1],y[2]]);
}
