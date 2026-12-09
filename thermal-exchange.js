// Closed two-lump conduction, constant heat capacities and conductance (SI).
// Exact analytic model, evaluated in binary64; no material/energy state mutation.
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS THERMAL EXCHANGE: '+msg);};
export function exchangeLumpedHeat({temperatureAK,temperatureBK,capacityAJperK,capacityBJperK,conductanceWperK,durationS}={}){
 const values=[temperatureAK,temperatureBK,capacityAJperK,capacityBJperK,conductanceWperK,durationS];
 req(values.every(x=>typeof x==='number'&&Number.isFinite(x)&&x>=0),'finite nonnegative input');
 req(capacityAJperK>0&&capacityBJperK>0,'positive capacities');
 const reduced=1/(1/capacityBJperK+1/capacityAJperK);
 req(Number.isFinite(reduced)&&reduced>0,'capacity range');
 const exposure=conductanceWperK*durationS;
 req(Number.isFinite(exposure),'conductance-duration range');
 const fraction=exposure===0?0:-Math.expm1(-exposure/reduced);
 const heatFromAToBJ=reduced*(temperatureAK-temperatureBK)*fraction;
 const a=temperatureAK-heatFromAToBJ/capacityAJperK,b=temperatureBK+heatFromAToBJ/capacityBJperK;
 const energyResidualJ=capacityAJperK*(a-temperatureAK)+capacityBJperK*(b-temperatureBK);
 req([heatFromAToBJ,a,b,energyResidualJ].every(Number.isFinite)&&a>=0&&b>=0,'numeric range');
 return {temperatureAK:a,temperatureBK:b,heatFromAToBJ,energyResidualJ,model:'closed constant two-lump conduction'};
}
