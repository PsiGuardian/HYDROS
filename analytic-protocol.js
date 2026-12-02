import {advanceAnalytic,inspectAnalytic,ANALYTIC_PORT_VERSION} from './structure-analytic.js';
export function createAnalyticProtocol(){return req=>{const id=req?.id??null;try{
 if(!req||req.version!==1||!['capabilities','inspect','advance'].includes(req.command)||Object.keys(req).some(k=>!['id','version','command','args'].includes(k)))throw new Error('invalid analytic request');
 const a=req.args??{};const value=req.command==='capabilities'?{version:ANALYTIC_PORT_VERSION,commands:['capabilities','inspect','advance'],semantics:'continuous-not-verlet'}:req.command==='inspect'?inspectAnalytic(a.snapshot,a.duration):advanceAnalytic(a.snapshot,a.duration,a.options);
 return {id,version:1,ok:true,value};
 }catch(e){return {id,version:1,ok:false,error:String(e.message??e)}}}}
