// Fixed-pressure ideal enthalpy reference model, one constituent, no gas mechanics.
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS THERMOPHASE: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
function spec(x){
 req(x&&num(x.meltingK,1,1e5)&&num(x.boilingK,x.meltingK+1e-6,1e5)&&[x.cpSolidJKgK,x.cpLiquidJKgK,x.cpVapourJKgK,x.fusionJkg,x.vaporizationJkg].every(n=>num(n,1e-6,1e9)),'coefficients');
 return {meltingK:x.meltingK,boilingK:x.boilingK,cpSolidJKgK:x.cpSolidJKgK,cpLiquidJKgK:x.cpLiquidJKgK,cpVapourJKgK:x.cpVapourJKgK,fusionJkg:x.fusionJkg,vaporizationJkg:x.vaporizationJkg};
}
export function thermalPhaseState({massG,enthalpyJ,material}={}){
 req(Number.isSafeInteger(massG)&&massG>0&&massG<=1e9&&num(enthalpyJ,0,1e15),'state');
 const c=spec(material),mass=massG/1000,h=enthalpyJ/mass;
 const a=c.cpSolidJKgK*c.meltingK,b=a+c.fusionJkg,d=b+c.cpLiquidJKgK*(c.boilingK-c.meltingK),e=d+c.vaporizationJkg;
 req(a<b&&b<d&&d<e,'enthalpy resolution');
 let temperatureK,fractions;
 if(h<a){temperatureK=h/c.cpSolidJKgK;fractions=[1,0,0];}
 else if(h<b){const f=(h-a)/c.fusionJkg;temperatureK=c.meltingK;fractions=[1-f,f,0];}
 else if(h<d){temperatureK=c.meltingK+(h-b)/c.cpLiquidJKgK;fractions=[0,1,0];}
 else if(h<e){const f=(h-d)/c.vaporizationJkg;temperatureK=c.boilingK;fractions=[0,1-f,f];}
 else{temperatureK=c.boilingK+(h-e)/c.cpVapourJKgK;fractions=[0,0,1];}
 req(num(temperatureK,0,1e5),'temperature range');
 return {version:1,massG,enthalpyJ,material:c,temperatureK,fractions};
}
export function thermalPhaseExchange(state,heatJ){
 req(state?.version===1&&num(heatJ,-1e15,1e15),'exchange');
 const before=thermalPhaseState(state),next=thermalPhaseState({...before,enthalpyJ:before.enthalpyJ+heatJ});
 req(heatJ===0||next.enthalpyJ!==before.enthalpyJ,'heat below numerical resolution');
 return {state:next,heatJ,energyResidualJ:next.enthalpyJ-before.enthalpyJ-heatJ};
}
export const thermophasePort=Object.freeze({version:1,create:thermalPhaseState,exchange:thermalPhaseExchange});
