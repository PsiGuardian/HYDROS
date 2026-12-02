/** Illustrative, deterministic laboratory fixtures; not a mandatory object catalogue. */
const node=(position,extra={})=>({position,mass:1,...extra}),bar=(a,b,extra={})=>({a,b,young:100,area:1,...extra});
export const STRUCTURE_SCENARIOS=Object.freeze(['bend','rotation','collision','fall','break']);
export function structureScenario(mode,{rigidity=3,damping=.2}={}){
 const c={nodes:[],bars:[],maxStep:.004,damping};let loadNode=0,load=-2;
 if(mode==='bend'){c.nodes=Array.from({length:7},(_,i)=>node([i*.35-1.05,0,0],{fixed:i===0||i===6,displacement:i===3?[0,-.08,0]:[0,0,0]}));c.bars=Array.from({length:6},(_,i)=>bar(i,i+1));c.hinges=Array.from({length:5},(_,i)=>({a:i,b:i+1,c:i+2,rigidity}));loadNode=3}
 else if(mode==='rotation'){c.nodes=[node([0,0,0],{fixed:true}),node([1,0,0],{displacement:[-.4,.8,0],velocity:[-.4,.3,0]})];c.bars=[bar(0,1)];loadNode=1}
 else if(mode==='collision'){c.nodes=[node([-.65,0,0],{radius:.12,velocity:[1,0,0]}),node([.65,0,0],{radius:.12,velocity:[-1,0,0]})];c.contactPairs=[{a:0,b:1,stiffness:1500}];load=0}
 else if(mode==='fall'){c.nodes=[node([0,.8,0],{radius:.12,velocity:[.2,0,0]})];c.planes=[{normal:[0,1,0],offset:0,stiffness:1800,nodes:[0]}];c.gravity=[0,-9.81,0];load=0}
 else if(mode==='break'){c.nodes=[node([-.5,0,0],{fixed:true}),node([.5,0,0],{velocity:[1,0,0]})];c.bars=[bar(0,1,{tensileLimit:5})];loadNode=1}
 else throw new RangeError('unknown scenario');
 return {config:c,loadNode,load};
}
