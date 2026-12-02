import {scenario} from '../examples/multiphysics-scenarios.js';
import {compileUniformDrag,advanceMultiphysics,auditMultiphysics,auditClosedInterval} from '../index.js';
const $=id=>document.getElementById(id);let state,branch;
const display=()=>{const t=Number($('instant').value);$('time').value=t.toFixed(2);$('analytic').textContent=JSON.stringify(branch.sample(t),null,2)};
function act(fn){try{$('status').textContent='';fn()}catch(e){$('status').textContent=e.message}}
function compile(){const next=scenario({conductance:0,drag:Number($('drag').value)}),p=compileUniformDrag(next,2);state=next;branch=p;display();$('result').textContent=''}
$('compile').onclick=()=>act(compile);$('instant').oninput=()=>act(display);$('compare').onclick=()=>act(()=>{const t=Number($('instant').value);if(t===0)throw Error('Choisir un temps positif');const r=advanceMultiphysics(state,t,{maxWindow:.025}),a=branch.sample(t);$('result').textContent=JSON.stringify({positionError:Math.hypot(...a.position.map((x,i)=>x-r.report.structure.positions[0][i])),velocityError:Math.hypot(...a.velocity.map((x,i)=>x-r.report.structure.velocities[0][i])),audit:auditMultiphysics(r.state)},null,2)});
$('audit').onclick=()=>act(()=>{const s=scenario({vortex:true,velocity:[2,-3,1]}),r=advanceMultiphysics(s,.5,{maxWindow:.025});$('result').textContent=JSON.stringify({audit:auditMultiphysics(r.state),closedInterval:auditClosedInterval(s,r.state)},null,2)});act(compile);
