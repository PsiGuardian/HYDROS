import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {cinematicaPort as cin} from '../cinematica.js';
import {createStabilitasFixture,runStabilitasFixture} from './stabilitas-fixture.js';
const s=createStabilitasFixture(),m=s.event.mechanics,tracks=s.event.profile.legs.flatMap(l=>[{...l.advance,target:0},{...l.lift,target:s.event.profile.extensionM}]);
const individual=()=>tracks.map(t=>cin.feedback(m,t)),batch=()=>cin.feedbackBatch(m,tracks);
if(JSON.stringify(individual())!==JSON.stringify(batch()))throw Error('feedback mismatch');
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const [mode,fn] of [['individual',individual],['batch',batch]]){for(let i=0;i<20;i++)fn();const t=performance.now(),cpu=process.cpuUsage();for(let i=0;i<200;i++)fn();const c=process.cpuUsage(cpu);console.log(JSON.stringify({mode,count:200,meanElapsedMs:(performance.now()-t)/200,meanCpuMs:(c.user+c.system)/200000,rssBytes:process.memoryUsage().rss}));}
for(const [name,opts,goal] of [['baseline',{},8],['steering',{steering:true},8],['refined',{sampleS:.002},4],['solver-only',{actuationSteps:4},4]]){const start=performance.now(),cpu=process.cpuUsage(),{report:r}=runStabilitasFixture(opts,goal);const c=process.cpuUsage(cpu);delete r.transitions;console.log(JSON.stringify({name,...r,elapsedMs:performance.now()-start,cpuMs:(c.user+c.system)/1000,rssBytes:process.memoryUsage().rss}));}
