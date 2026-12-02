import {materialBar} from './materials.js';
import {STRUCTURE_LIMITS} from './structure.js';
/** Non-consuming nominal constitutive descriptor, explicitly axis-selected. No bending/contact inference. */
export function materialStructureBar(registry,ref,geometry,{fracture='none'}={}){
 if(!['none','tension','compression','symmetric'].includes(fracture))throw new RangeError('invalid fracture assumption');
 const result=materialBar(registry,ref,geometry);if(result.status!=='ok')return result;
 if(geometry.a>=STRUCTURE_LIMITS.nodes||geometry.b>=STRUCTURE_LIMITS.nodes||geometry.length<=1e-12||result.bar.area<1e-12||result.bar.area>1e9||result.bar.young<1e-9||result.bar.young>1e15)return {status:'unsupported',physicalRef:result.physicalRef,reason:'geometry or coefficients outside STRUCTURE v1 domain',inventoryCommitted:false};
 const rupture=registry.evaluate(ref).properties.ruptureStress;
 if(fracture!=='none'&&rupture===null)return {status:'insufficient-data',missing:['ruptureStress'],physicalRef:result.physicalRef,inventoryCommitted:false};
 return {...result,bar:{...result.bar,tensileLimit:['tension','symmetric'].includes(fracture)?rupture.value:null,compressiveLimit:['compression','symmetric'].includes(fracture)?rupture.value:null},fractureAssumption:fracture,properties:{...result.properties,ruptureStress:rupture},approximation:'nominal axial coefficients; selected material principal axis follows bar; scalar rupture threshold when requested',inventoryCommitted:false};
}
