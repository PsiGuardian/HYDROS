// KINESIS v1: conservative static envelope and reverse stride, not dynamics.
import {cellAt,move,path,distance} from './natura.js';
import {terrainHeight} from './world-geometry.js';
const envelopes=Object.freeze({chicken:.60,mammoth:.58,dance:.68,reverse:.34});
export function motorEnvelope(grid,from,target,kind,scale=1){
 if(!Object.hasOwn(envelopes,kind)||!Number.isFinite(scale)||scale<.38||scale>1||cellAt(grid,from)===null||cellAt(grid,target)===null)throw RangeError('HYDROS KINESIS invalid request');
 const radiusM=envelopes[kind]*scale,heightM=1.85*scale,maxM=kind==='reverse'?.9*scale:0;
 const denied=reason=>({version:1,accepted:false,reason,position:{...from},distanceM:0});
 // The clearance cylinder is deliberately larger than the normal walking body.
 if(!path(grid,from,from,.1,radiusM,heightM).accepted)return denied('clearance');
 const h=terrainHeight(from.x,from.z);
 for(const [x,z] of [[radiusM,0],[-radiusM,0],[0,radiusM],[0,-radiusM]])if(Math.abs(terrainHeight(from.x+x,from.z+z)-h)>radiusM*.40)return denied('slope');
 const position=maxM?move(grid,from,target,maxM):{...from};
 if(maxM&&(distance(from,position)<1e-8||!path(grid,from,position,maxM,radiusM,heightM).accepted))return denied('reverse-path');
 return {version:1,accepted:true,reason:null,position,distanceM:distance(from,position)};
}
export const kinesisPort=Object.freeze({version:1,evaluate:motorEnvelope});
