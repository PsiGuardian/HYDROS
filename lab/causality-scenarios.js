/** Deterministic fixtures; no recipe or object catalogue. */
export function causalChain(n=512,mode='local'){
 if(!Number.isInteger(n)||n<4||n>512||!['local','islands','dense'].includes(mode))throw new RangeError('invalid fixture');
 const nodes=Array.from({length:n},(_,i)=>({position:[i,0,0],mass:1,fixed:mode==='islands'?i%16===0:i===0,displacement:(mode==='dense'&&i>0)?[0,(i%2?.02:-.02),0]:i===n-1?[0,.1,0]:[0,0,0]}));
 const bars=[],hinges=[];for(let i=0;i<n-1;i++)if(mode!=='islands'||i%16!==15)bars.push({a:i,b:i+1,young:100,area:1});for(let i=0;i<n-2;i++)if(mode!=='islands'||i%16<14)hinges.push({a:i,b:i+1,c:i+2,rigidity:3});
 return {nodes,bars,hinges,maxStep:.005};
}
