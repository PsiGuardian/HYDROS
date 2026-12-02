// Illustrative SI parameters, not a calibrated materials database. Solids assumed dry, linear, isotropic.
const raw=[['stone','Pierre',0,2700,2.5,790,50e9,0,500e6],['wood','Bois',1,600,.14,1700,10e9,16e6,35e6],['fiber','Fibres',2,1300,.09,1400,3e9,15e6,15e6],['clay','Argile sèche',4,1800,.8,1000,2e9,0,10e6]];
export const SOLIDS=Object.freeze(raw.map(([id,label,bit,density,conductivity,heatCapacity,young,combustionEnergy,hardness])=>Object.freeze({id,label,bit,density,conductivity,heatCapacity,young,combustionEnergy,hardness})));
export const DESIGN_SPACE=Object.freeze({porosities:Object.freeze([0,.2,.4]),aspects:Object.freeze([.25,1,4]),fractions:Object.freeze([0,25,50,75]),orientations:Object.freeze(['parallel','series'])});
const {porosities:POROSITIES,aspects:ASPECTS,fractions:FRACTIONS,orientations:ORIENTATIONS}=DESIGN_SPACE;
export const SPECIMEN_MASS_G=120, PROBE_HEAT_J=60;
const MASS_G=SPECIMEN_MASS_G,HEAT_J=PROBE_HEAT_J,G=9.81;
const ensure=(v,m)=>{if(!v)throw new RangeError('HYDROS: '+m);};
const sum=xs=>xs.reduce((a,b)=>a+b,0);
export const REFERENCE_FLUID=Object.freeze({density:1000,viscosity:.001,temperature:293.15,velocity:Object.freeze([0,0,0])});
export function validateFluid(f){ensure(f&&Number.isFinite(f.density)&&f.density>0&&f.density<=30000&&Number.isFinite(f.viscosity)&&f.viscosity>0&&f.viscosity<=10000&&Number.isFinite(f.temperature)&&f.temperature>0&&f.temperature<=5000&&Array.isArray(f.velocity)&&f.velocity.length===3&&f.velocity.every(x=>Number.isFinite(x)&&Math.abs(x)<=1000),'invalid SI fluid');return {density:f.density,viscosity:f.viscosity,temperature:f.temperature,velocity:f.velocity.slice()};}
/** Canonical two-component specimen. Fraction is percent MASS of b, not volume. */
export function normalizeDesign(d){ensure(d&&Number.isInteger(d.a)&&d.a>=0&&d.a<SOLIDS.length&&Number.isInteger(d.b)&&d.b>=0&&d.b<SOLIDS.length&&FRACTIONS.includes(d.fraction)&&POROSITIES.includes(d.porosity)&&ASPECTS.includes(d.aspect)&&ORIENTATIONS.includes(d.orientation),'invalid design');let {a,b,fraction,porosity,aspect,orientation}=d;if(a===b||fraction===0){b=a;fraction=0;orientation='parallel';}else if(a>b){[a,b]=[b,a];fraction=100-fraction;}return {a,b,fraction,porosity,aspect,orientation};}
export function designId(d){const x=normalizeDesign(d);return [x.a,x.b,x.fraction,x.porosity,x.aspect,x.orientation].join(':');}
export function designInputs(d){const x=normalizeDesign(d),mass=Array(SOLIDS.length).fill(0);mass[x.a]+=MASS_G*(100-x.fraction)/100;mass[x.b]+=MASS_G*x.fraction/100;return mass;}
/** Idealized connected axial pores and layered/parallel solids. No chemical reaction or material fracture. */
export function evaluateDesign(d){const x=normalizeDesign(d),grams=designInputs(x),mass=MASS_G/1000,volumes=grams.map((g,i)=>g/1000/SOLIDS[i].density),solidVolume=sum(volumes),weights=volumes.map(v=>v/solidVolume),volume=solidVolume/(1-x.porosity),width=Math.cbrt(volume/x.aspect),length=x.aspect*width,area=width**2;
 const mix=(key,series)=>series?1/sum(weights.map((w,i)=>w/SOLIDS[i][key])):sum(weights.map((w,i)=>w*SOLIDS[i][key]));
 const young=(1-x.porosity)*mix('young',x.orientation==='series'),conductivity=(1-x.porosity)*mix('conductivity',x.orientation==='series')+x.porosity*.026;
 const heatCapacity=sum(grams.map((g,i)=>g/1000*SOLIDS[i].heatCapacity));
 return {id:designId(x),design:x,mass,solidVolume,volume,density:mass/volume,porosity:x.porosity,length,width,area,young,conductivity,heatCapacity,thermalResistance:length/(conductivity*area),stiffness:young*area/length,deltaTemperature:HEAT_J/heatCapacity,combustionPotentialJ:sum(grams.map((g,i)=>g/1000*SOLIDS[i].combustionEnergy)),hardnessRange:SOLIDS.filter((_,i)=>grams[i]>0).map(m=>m.hardness).sort((a,b)=>a-b).filter((_,i,arr)=>i===0||i===arr.length-1),poreVolume:volume-solidVolume};}
/** Open pores flood in equilibrium: only solid volume displaces fluid; drag is deliberately NOT solved. */
export function probeFluid(specimen,fluid=REFERENCE_FLUID){const f=validateFluid(fluid),buoyantForce=f.density*G*specimen.solidVolume,weight=specimen.mass*G,speed=Math.hypot(...f.velocity);return {fluid:f,buoyantForce,weight,netForce:buoyantForce-weight,reynolds:f.density*speed*specimen.width/f.viscosity};}
