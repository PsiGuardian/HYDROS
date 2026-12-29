// Closed square cells, one homogeneous granular matrix and one liquid.
// Stocks in grams. boundG is the retained subset of liquidG, never additive.
// Effective law for a homogeneous blend, not a phase separation model.
export function porousResponse({fractions,wet,relativeStrength,pressurePa=0}) {
  if(!Array.isArray(fractions)||fractions.length!==3||
    !Array.from(fractions).every(n=>Number.isFinite(n)&&n>=0)||
    Math.abs(fractions.reduce((a,b)=>a+b,0)-1)>1e-8||
    ![wet,relativeStrength,pressurePa].every(Number.isFinite)||wet<0||wet>1||
    relativeStrength<=0||relativeStrength>10||pressurePa<0)throw new RangeError('porous response')
  const [loam,sand,clay]=fractions
  const mud=Math.max(0,(wet-.32)/.68)*(loam+.25*sand+clay)
  const resistance=relativeStrength*(1+(.65*sand-.3)*wet)
  const threshold=(.018*loam+.009*sand+.044*clay)*resistance
  const sinkM=Math.min(.025,.01*pressurePa/35000*mud/resistance)
  return {resistance,threshold,sinkM,mud,capacity:.55*loam+.7*sand+.26*clay,settling:1.1*loam+2*sand+.6*clay}
}
export function stepPorousRelief(cells, policy) {
  const {width, pitchM, bulkKgM3, liquidKgM3, porosity, slope, intakeMps, mobility, dt} = policy
  const require = ok => { if (!ok) throw new RangeError('HYDROS porous relief domain') }
  require(Array.isArray(cells) && cells.length > 0 && cells.length <= 65536 &&
    Number.isInteger(width) && width > 0 && cells.length % width === 0)
  require([pitchM,bulkKgM3,liquidKgM3,porosity,slope,intakeMps,mobility,dt].every(Number.isFinite) &&
    pitchM >= .001 && pitchM <= 100 && bulkKgM3 >= 1 && bulkKgM3 <= 1e5 &&
    liquidKgM3 >= 1 && liquidKgM3 <= 1e5 && porosity >= 0 && porosity < 1 &&
    slope >= 0 && slope <= 10 && intakeMps >= 0 && mobility >= 0 && dt > 0 && dt <= 1)
  const solidScale = pitchM ** 2 * bulkKgM3 * 1000
  const liquidScale = pitchM ** 2 * liquidKgM3 * 1000
  const law=policy.erosion
  if(law) require([law.threshold,law.capacity,law.settling,law.memory].every(Number.isFinite) &&
    law.threshold>=0 && law.capacity>=0 && law.capacity<=1 && law.settling>=0 && law.settling<=10 &&
    law.memory>=0 && law.memory<=.95)
  const next = Array.from(cells, c => {
    require(c && [c.solidG,c.liquidG,c.boundG].every(n => Number.isSafeInteger(n) && n >= 0 && n <= 1e12) &&
      c.boundG <= c.liquidG && Number.isFinite(c.baseM) && Math.abs(c.baseM) <= 1e5)
    if(!law){require((c.suspendedG??0)===0);return {...c}}
    const {suspendedG=0,vx=0,vz=0,threshold=law.threshold}=c
    require(Number.isFinite(threshold)&&threshold>=0)
    require(Number.isSafeInteger(suspendedG)&&suspendedG>=0&&suspendedG<=1e12 &&
      [vx,vz].every(v=>Number.isFinite(v)&&Math.abs(v)<=pitchM/dt+1e-8))
    return {...c,suspendedG,vx,vz,dx:0,dz:0,outG:0,erodedG:0,depositedG:0}
  })
  let slidG = 0, runoffG = 0, intakeG = 0
  let erodedG=0, depositedG=0, transportedG=0, displacedG=0
  // Optional surface indentation. Transfer matrix into adjacent rims.
  if(policy.load){
    const {index,depthM}=policy.load
    require(Number.isInteger(index)&&next[index]&&Number.isFinite(depthM)&&depthM>=0&&depthM<=pitchM)
    const source=next[index]
    const neighbours=[index-width,index+width]
    if(index%width) neighbours.push(index-1)
    if((index+1)%width) neighbours.push(index+1)
    const rim=neighbours.filter(i=>next[i])
    let left=Math.min(source.solidG,Math.floor(depthM*solidScale))
    for(const [k,i] of rim.entries()){
      const g=Math.ceil(left/(rim.length-k))
      source.solidG-=g;next[i].solidG+=g;displacedG+=g;left-=g
    }
  }
  const elevation = c => c.baseM + c.solidG / solidScale
  // Each edge is visited once. Pairwise half-difference bounds prohibit
  // crossing the equilibrium in a single exchange. Alternate sweep on request.
  function edges(exchange) {
    for (let k=0; k<next.length; k++) {
      const i = policy.reverse ? next.length-1-k : k
      if (i%width) exchange(next[i-1],next[i],0,1)
      if (i>=width) exchange(next[i-width],next[i],1,0)
    }
  }
  edges((a,b) => {
    if (elevation(a)<elevation(b)) [a,b]=[b,a]
    const excess = elevation(a)-elevation(b)-pitchM*slope
    const g = Math.min(a.solidG, Math.floor(excess*solidScale*Math.min(.5,dt*3)))
    if (g>0) { a.solidG-=g; b.solidG+=g; slidG+=g }
  })
  for (const c of next) {
    const capacity = Math.floor(c.solidG/solidScale*porosity*liquidScale)
    c.boundG = Math.min(capacity,c.boundG)
    const g = Math.min(capacity-c.boundG,c.liquidG-c.boundG,Math.floor(intakeMps*liquidScale*dt))
    c.boundG+=g
    intakeG+=g
  }
  const head = c => elevation(c)+(c.liquidG-c.boundG)/liquidScale
  edges((a,b,x,z) => {
    if (head(a)<head(b)) { [a,b]=[b,a]; x=-x; z=-z }
    const free=a.liquidG-a.boundG
    if(!free)return
    const drop=head(a)-head(b)
    // Directional persistence modulates downhill exchange, never reverses head.
    const bias=law?law.memory*(x*a.vx+z*a.vz)*dt/pitchM:0
    const g=Math.min(free,Math.floor(drop*liquidScale*Math.min(.5,mobility*dt*(1+bias))))
    if(g<=0)return
    if(law){
      const ratio=law.capacity*Math.min(1,Math.max(0,drop/pitchM-(a.threshold??law.threshold))*8)
      const carried=Math.floor(a.suspendedG*g/free)
      const entrain=Math.min(a.solidG,Math.max(0,Math.floor(g*ratio)-carried))
      a.solidG-=entrain
      a.erodedG+=entrain; erodedG+=entrain
      a.suspendedG-=carried
      b.suspendedG+=carried+entrain
      transportedG+=carried+entrain
      a.dx+=g*x; a.dz+=g*z; a.outG+=g
    }
    a.liquidG-=g; b.liquidG+=g; runoffG+=g
  })
  if(law)for(const c of next){
    const free=c.liquidG-c.boundG
    const f=pitchM/dt/Math.max(1,c.outG+free)
    c.vx=c.dx*f; c.vz=c.dz*f
    const fraction=free?Math.min(1,law.settling*dt*free/(free+c.outG)):1
    const g=Math.min(c.suspendedG,Math.ceil(c.suspendedG*fraction))
    c.solidG+=g;c.suspendedG-=g;c.depositedG=g;depositedG+=g
    c.boundG=Math.min(c.boundG,Math.floor(c.solidG/solidScale*porosity*liquidScale))
    require(c.suspendedG<=1e12)
  }
  require(next.every(c => c.solidG<=1e12 && c.liquidG<=1e12))
  return {cells:next,slidG,runoffG,intakeG,erodedG,depositedG,transportedG,displacedG}
}
