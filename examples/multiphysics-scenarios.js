import {HydrosFluids,HydrosThermos,HydrosStructure,taylorGreen,createMultiphysicsState} from '../index.js';
export function scenario({vortex=false,drag=2,conductance=1,viscosity=null,damping=0,velocity=[2,0,0],temperature=320,fluidTemperature=300,power=0,bars=false,nx=8}={}){
 const length=2*Math.PI,flow=new HydrosFluids({nx,viscosity:.05,...(vortex?(({u,v})=>({u,v}))(taylorGreen(nx)): {})}),thermal=new HydrosThermos({nx,lengthX:length,density:1,heatCapacity:2,temperature:fluidTemperature,boundary:'periodic',power}),structure=new HydrosStructure({nodes:bars?[{position:[0,0,0],mass:1,fixed:true},{position:[1,0,0],mass:2,velocity}]:[{position:[1,0,0],mass:2,velocity}],bars:bars?[{a:0,b:1,young:20,area:1}]:[],damping});
 return createMultiphysicsState({fluid:flow.snapshot(),thermal:thermal.snapshot(),structure:structure.snapshot(),links:[{node:bars?1:0,cell:0,drag,conductance,heatCapacity:4,temperature}],viscosity});
}
