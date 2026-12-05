// CONTACT v1 candidate: instantaneous isolated solid-sphere impact in SI.
const requireContact=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS CONTACT: '+msg);};
const add=(a,b)=>a.map((v,i)=>v+b[i]);
const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const mul=(a,s)=>a.map(v=>v*s);
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
const scalar=(x,min,max)=>typeof x==='number'&&Number.isFinite(x)&&x>=min&&x<=max;
const vec=(x,max)=>Array.isArray(x)&&x.length===3&&Array.from(x).every(v=>scalar(v,-max,max));
function body(b){
 requireContact(b&&typeof b.id==='string'&&b.id.length>0&&b.id.length<=128,'identity');
 requireContact(scalar(b.massKg,1e-6,1e6)&&scalar(b.radiusM,1e-4,1e3),'mass/radius');
 requireContact(vec(b.positionM,1e6)&&vec(b.velocityMps,1e5)&&vec(b.angularRadps,1e5),'vector');
 return {id:b.id,massKg:b.massKg,radiusM:b.radiusM,positionM:b.positionM.slice(),velocityMps:b.velocityMps.slice(),angularRadps:b.angularRadps.slice()};
}
const inertia=b=>0.4*b.massKg*b.radiusM**2;
const kinetic=b=>0.5*b.massKg*dot(b.velocityMps,b.velocityMps)+0.5*inertia(b)*dot(b.angularRadps,b.angularRadps);
const momentum=b=>mul(b.velocityMps,b.massKg);
const angular=(b,origin)=>add(cross(sub(b.positionM,origin),momentum(b)),mul(b.angularRadps,inertia(b)));
function observe(a,b,origin){return {kineticJ:kinetic(a)+kinetic(b),momentumKgMps:add(momentum(a),momentum(b)),angularKgM2ps:add(angular(a,origin),angular(b,origin))};}
function pointVelocity(b,r){return add(b.velocityMps,cross(b.angularRadps,r));}
function apply(b,r,j){return {...b,velocityMps:add(b.velocityMps,mul(j,1/b.massKg)),angularRadps:add(b.angularRadps,mul(cross(r,j),1/inertia(b)))};}
export function evaluateSphereContact(first,second,policy){
 const a=body(first),b=body(second);
 requireContact(a.id!==b.id,'duplicate identity');
 requireContact(policy&&scalar(policy.restitution,0,1)&&scalar(policy.friction,0,10)&&scalar(policy.contactToleranceM,0,1e-5),'policy');
 const d=sub(b.positionM,a.positionM),distance=norm(d),gap=distance-a.radiusM-b.radiusM;
 const origin=a.positionM.slice(),before=observe(a,b,origin);
 const refusal=reason=>({version:1,accepted:false,reason,gapM:gap,bodies:[a,b],before,after:before,impulseNs:[0,0,0],normalImpulseNs:0,tangentialImpulseNs:0,lossJ:0,energyResidualJ:0});
 if(distance===0||gap < -policy.contactToleranceM)return refusal('overlap');
 if(gap>policy.contactToleranceM)return refusal('separated');
 const n=mul(d,1/distance);
 // A shared contact point preserves internal angular momentum even within admitted geometric tolerance.
 const ra=mul(n,(distance+a.radiusM-b.radiusM)/2),rb=sub(ra,d);
 const relative=sub(pointVelocity(b,rb),pointVelocity(a,ra)),vn=dot(relative,n);
 if(vn>=0)return refusal('not-approaching');
 const inverseMass=1/a.massKg+1/b.massKg;
 const jn=-(1+policy.restitution)*vn/inverseMass;
 const tangent=sub(relative,mul(n,vn)),speed=norm(tangent);
 const kt=inverseMass+dot(ra,ra)/inertia(a)+dot(rb,rb)/inertia(b);
 const jt=Math.min(speed/kt,policy.friction*jn);
 const tangentUnit=speed===0?[0,0,0]:mul(tangent,1/speed);
 const impulse=add(mul(n,jn),mul(tangentUnit,-jt));
 const aa=apply(a,ra,mul(impulse,-1)),bb=apply(b,rb,impulse);
 // Enforce the same supported numeric range at output; reject atomically otherwise.
 body(aa);body(bb);
 const after=observe(aa,bb,origin);
 const normalLoss=0.5*(1-policy.restitution**2)*vn**2/inverseMass;
 const frictionLoss=jt*(speed-0.5*kt*jt);
 const lossJ=normalLoss+frictionLoss;
 const energyResidualJ=after.kineticJ-before.kineticJ+lossJ;
 requireContact([lossJ,energyResidualJ,...impulse,...after.momentumKgMps,...after.angularKgM2ps].every(Number.isFinite),'numeric result');
 return {version:1,accepted:true,reason:null,gapM:gap,bodies:[aa,bb],before,after,impulseNs:impulse,normalImpulseNs:jn,tangentialImpulseNs:jt,lossJ,energyResidualJ};
}
export const contactPort=Object.freeze({version:1,evaluateSphereContact});

/** Orthonormal contact frame from an oriented unit normal and a heading.
 * Normal points from support into body; lateral = normal x forward. */
export function buildContactFrame({normal,heading}={}){
 requireContact(vec(normal,1)&&Math.abs(norm(normal)-1)<=1e-10&&vec(heading,1)&&Math.abs(norm(heading)-1)<=1e-10,'unit contact directions');
 const n=mul(normal,1/norm(normal)),projected=sub(heading,mul(n,dot(heading,n))),length=norm(projected);
 requireContact(length>1e-8,'degenerate contact heading');
 const forward=mul(projected,1/length),lateral=cross(n,forward);
 return {version:1,normal:n,forward,lateral};
}

/** Pure force/velocity dual projection at a point on one rigid body.
 * Does not solve contact, infer a normal load, clip forces or advance time. */
export function evaluateOrientedContact({normal,heading,leverM,velocityMps,angularRadps,normalN,longitudinalN,lateralN,friction}={}){
 const frame=buildContactFrame({normal,heading});
 requireContact(vec(leverM,1e3)&&vec(velocityMps,1e5)&&vec(angularRadps,1e5)&&scalar(normalN,0,1e9)&&scalar(longitudinalN,-1e9,1e9)&&scalar(lateralN,-1e9,1e9)&&scalar(friction,0,10),'oriented contact parameters');
 const basis=[frame.normal,frame.forward,frame.lateral],componentsN=[normalN,longitudinalN,lateralN];
 const forceN=basis.reduce((sum,d,i)=>add(sum,mul(d,componentsN[i])),[0,0,0]),momentNm=cross(leverM,forceN);
 const pointVelocityMps=pointVelocity({velocityMps,angularRadps},leverM),componentsMps=basis.map(d=>dot(d,pointVelocityMps));
 const powerW=dot(forceN,velocityMps)+dot(momentNm,angularRadps),contactPowerW=dot(componentsN,componentsMps);
 const tangentN=Math.hypot(longitudinalN,lateralN),limitN=friction*normalN;
 return {version:1,frame,forceN,momentNm,pointVelocityMps,componentsMps,powerW,contactPowerW,powerResidualW:powerW-contactPowerW,tangentN,limitN,withinFrictionCone:tangentN<=limitN};
}

/** Generalized point-velocity Jacobian. Each column gives the world velocity
 * of the contact carrier per unit generalized speed. Rolling speed is positive
 * forward; its contribution to the longitudinal slip row is -radiusM. */
export function buildContactJacobian({normal,heading,pointColumns,spinIndex,radiusM}={}){
 const frame=buildContactFrame({normal,heading});
 requireContact(Array.isArray(pointColumns)&&pointColumns.length>=1&&pointColumns.length<=32&&Array.from(pointColumns).every(c=>vec(c,1e3)),'contact columns');
 requireContact(spinIndex===undefined?radiusM===undefined:Number.isInteger(spinIndex)&&spinIndex>=0&&spinIndex<pointColumns.length&&scalar(radiusM,.001,5)&&pointColumns[spinIndex].every(x=>x===0),'rolling column');
 const rows=[frame.normal,frame.forward,frame.lateral].map(d=>pointColumns.map(c=>dot(d,c)));
 if(spinIndex!==undefined)rows[1][spinIndex]=-radiusM;
 return {version:1,frame,rows};
}
