// Closed square cells, one homogeneous granular matrix and one liquid.
// Stocks in grams. boundG is the retained subset of liquidG, never additive.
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
  const next = Array.from(cells, c => {
    require(c && [c.solidG,c.liquidG,c.boundG].every(n => Number.isSafeInteger(n) && n >= 0 && n <= 1e12) &&
      c.boundG <= c.liquidG && Number.isFinite(c.baseM) && Math.abs(c.baseM) <= 1e5)
    return {...c}
  })
  let slidG = 0, runoffG = 0, intakeG = 0
  const elevation = c => c.baseM + c.solidG / solidScale
  // Each edge is visited once. Pairwise half-difference bounds prohibit
  // crossing the equilibrium in a single exchange. Alternate sweep on request.
  function edges(exchange) {
    for (let k=0; k<next.length; k++) {
      const i = policy.reverse ? next.length-1-k : k
      if (i%width) exchange(next[i-1],next[i])
      if (i>=width) exchange(next[i-width],next[i])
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
  edges((a,b) => {
    if (head(a)<head(b)) [a,b]=[b,a]
    const g = Math.min(a.liquidG-a.boundG,Math.floor((head(a)-head(b))*liquidScale*Math.min(.5,mobility*dt)))
    if (g>0) { a.liquidG-=g; b.liquidG+=g; runoffG+=g }
  })
  require(next.every(c => c.solidG<=1e12 && c.liquidG<=1e12))
  return {cells:next,slidG,runoffG,intakeG}
}
