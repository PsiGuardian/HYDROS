# HYDROS 1.5.22 · porous-relief v1

Load porous-relief.stepPorousRelief through plugin.js or import porous-relief.js. Call once per externally scheduled fixed step. No mutation or internal clock.

Pass a dense rectangular row-major array of {baseM,solidG,liquidG,boundG} and {width,pitchM,bulkKgM3,liquidKgM3,porosity,slope,intakeMps,mobility,dt,reverse}. Retained liquid is a subset of total liquid. Slope is the tangent of the repose angle. Mobility is a first-order relaxation rate in inverse seconds. dt is in seconds. Return cells and gross edge transfers slidG, runoffG plus intakeG.

Closed boundaries, four neighbours, homogeneous dry bulk density, fixed vertical datum per cell. Relax supercritical slopes, release displaced pore liquid, absorb up to available pore capacity and intake budget, then relax free-surface heads. Exchange is sequential and limited by available stock and head equality. Alternate reverse each step to reduce sweep bias. Integer rounding suppresses sub-gram fluxes. No momentum, erosion, capillary diffusion or transport of bound water with grains. This reduced model is for prototyping and requires calibration.

Run node --test tests/porous-relief.test.js for conservation, ABI, barrier removal, invalid inputs and timing.
