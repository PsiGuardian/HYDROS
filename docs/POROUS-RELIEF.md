# HYDROS 1.5.23 · porous-relief v1

Load porous-relief.stepPorousRelief through plugin.js or import porous-relief.js. Call once per externally scheduled fixed step. No mutation or internal clock.

Pass a dense rectangular row-major array of {baseM,solidG,liquidG,boundG} and {width,pitchM,bulkKgM3,liquidKgM3,porosity,slope,intakeMps,mobility,dt,reverse}. Retained liquid is a subset of total liquid. Slope is the tangent of the repose angle. Mobility is a first-order relaxation rate in inverse seconds. dt is in seconds. Return cells and gross edge transfers slidG, runoffG plus intakeG.

Closed boundaries, four neighbours, homogeneous dry bulk density, fixed vertical datum per cell. Relax supercritical slopes, release displaced pore liquid, absorb up to available pore capacity and intake budget, then relax free-surface heads. Exchange is sequential and limited by available stock and head equality. Alternate reverse each step to reduce sweep bias. Integer rounding suppresses sub-gram fluxes. The default mode omits sediment transport. No capillary diffusion or transport of bound water with grains. This reduced model is for prototyping and requires calibration.

Run node --test tests/porous-relief.test.js for conservation, ABI, barrier removal, invalid inputs and timing.

## Optional transport

Supply policy.erosion with threshold (nonnegative head gradient), capacity (0 to 1 g/g), settling (0 to 10 per second), memory (0 to 0.95). Supply optional per-cell threshold, suspendedG and outgoing velocities vx, vz in m/s along row and column indices. Keep pitch and dt fixed. Carry the returned suspendedG, vx, vz between calls. Solid stock equals solidG plus suspendedG. Retained water belongs to liquidG. Disabling erosion requires settling all suspension first.

A downhill edge carries the donor suspension proportionally. Spare carrying capacity above the critical gradient entrains grains. Existing suspension settles preferentially in quiet cells. Dry cells deposit everything. Gross transportedG counts each edge crossed. The vector is a discharge-weighted travel estimate. Its projection biases the next exchange subject to the same head cap. It does not solve momentum conservation.

porousResponse takes fractions [loam,sand,clay] summing to one, wet in [0,1], relativeStrength and optional pressurePa. It gives an illustrative bulk law including sinkM. policy.load {index,depthM} displaces matrix to adjacent cells once per applied load. These coefficients are uncalibrated. No structural failure solver or real dam prediction.
