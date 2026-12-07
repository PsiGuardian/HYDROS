import {HydrosVelocityMoments as Moments} from './dispersio.js';
import {HydrosVelocityOctree} from './dispersio-tree.js';
const fail=m=>{throw new RangeError('HYDROS ELECTIO: '+m);};
const finite=x=>typeof x==='number'&&Number.isFinite(x);
const modes=['tree','dense'];
/** Dense samples, stable centred moments cached in a binary tree of fixed chunks.
 * No subtraction of raw second moments, no accumulated downdate error. */
class DenseMoments {
 #size;#mass;#a;#nodes;#leaves;#chunk;
 constructor(size,mass,velocities){
  this.#size=size;this.#mass=mass;const n=size**3;
  this.#a=velocities===undefined?new Float64Array(3*n):Float64Array.from(velocities);
  this.#chunk=Math.min(32,n);this.#leaves=n/this.#chunk;this.#nodes=new Array(2*this.#leaves);
  for(let i=0;i<this.#leaves;i++)this.#nodes[this.#leaves+i]=this.#summarize(i);
  for(let i=this.#leaves-1;i>0;i--)this.#nodes[i]=this.#nodes[2*i].merge(this.#nodes[2*i+1]);
 }
 #summarize(i){return Moments.fromSamples(this.#a.subarray(3*i*this.#chunk,3*(i+1)*this.#chunk),this.#mass);}
 #offset(x,y,z){return 3*((z*this.#size+y)*this.#size+x);}
 sampleCell(x,y,z){const k=this.#offset(x,y,z);return Array.from(this.#a.subarray(k,k+3));}
 setVelocity(x,y,z,v){
  const k=this.#offset(x,y,z),old=this.#a.slice(k,k+3);
  if(old.every((a,i)=>Object.is(a,v[i])))return 0;
  const leaf=Math.floor(k/(3*this.#chunk)),updates=[];let i=this.#leaves+leaf;
  this.#a.set(v,k);
  try{
   let m=this.#summarize(leaf);updates.push([i,m]);
   while(i>1){m=i%2?this.#nodes[i-1].merge(m):m.merge(this.#nodes[i+1]);i>>=1;updates.push([i,m]);}
  }catch(e){this.#a.set(old,k);throw e;}
  for(const [j,m] of updates)this.#nodes[j]=m;
  return updates.length;
 }
 report(){return this.#nodes[1].report();}
 snapshot(){return this.#a.slice();}
 workReport(){return {mode:'dense',sampleValues:this.#a.length,momentNodes:2*this.#leaves-1,chunkCells:this.#chunk};}
}
/** One authoritative velocity representation. Conversion is explicit and atomic.
 * No simulation time, no implicit conversion, no hardware-specific cost guesses. */
export class HydrosVelocityField {
 #size;#mass;#state;#mode;
 constructor({size,massPerCell=1,velocities,mode='auto'}={}){
  if(!Number.isInteger(size)||size<1||size>64||(size&(size-1))!==0||!finite(massPerCell)||massPerCell<=0)fail('size or mass');
  if(velocities!==undefined&&(velocities?.length!==3*size**3||!Array.prototype.every.call(velocities,finite)))fail('velocity shape or value');
  if(mode==='auto')mode=velocities===undefined?'tree':'dense';
  if(!modes.includes(mode))fail('mode');this.#size=size;this.#mass=massPerCell;
  this.#state=this.#create(mode,velocities);this.#mode=mode;
 }
 #create(mode,velocities){return mode==='tree'?new HydrosVelocityOctree({size:this.#size,massPerCell:this.#mass,velocities}):new DenseMoments(this.#size,this.#mass,velocities);}
 #check(x,y,z){if(![x,y,z].every(v=>Number.isInteger(v)&&v>=0&&v<this.#size))fail('cell coordinates');}
 sampleCell(x,y,z){this.#check(x,y,z);return this.#state.sampleCell(x,y,z);}
 setVelocity(x,y,z,v){this.#check(x,y,z);if(v?.length!==3||!Array.from(v).every(finite))fail('velocity');return this.#state.setVelocity(x,y,z,Array.from(v));}
 report(){return this.#state.report();}
 snapshot(){return this.#state.snapshot();}
 workReport(){return this.#mode==='dense'?this.#state.workReport():{mode:'tree',...this.#state.workReport()};}
 convert(mode){if(!modes.includes(mode))fail('mode');if(mode===this.#mode)return false;
  const candidate=this.#create(mode,this.#state.snapshot());this.#state=candidate;this.#mode=mode;return true;
 }
 /** ECONOMIA: supplied measured or conservative cost bounds in common units.
  * Switch only if projected savings exceed conversion plus safety margin. */
 select({mode,horizon,currentCost,candidateCost,conversionCost,margin=0}={}){
  if(!modes.includes(mode)||!Number.isSafeInteger(horizon)||horizon<0||![currentCost,candidateCost,conversionCost,margin].every(v=>finite(v)&&v>=0))fail('cost contract');
  const saving=horizon*(currentCost-candidateCost)-conversionCost;
  if(!finite(saving))fail('cost overflow');
  const switched=mode!==this.#mode&&saving>margin?this.convert(mode):false;
  return {switched,mode:this.#mode,estimatedNetSaving:saving};
 }
}
