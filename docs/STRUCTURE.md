# HYDROS 0.6.0 — STRUCTURE (port v1)

## 1. Scope and authority

An independent 3D nodal model with geometric nonlinearity, axial elasticity, discrete straight-reference bending, frictionless penalty contacts and irreversible brittle bar failure. It is not a full continuum mechanics, beam, rigid-body, finite-element or fracture mechanics solver. No inventory is created/debited; nodal masses are supplied by the host and are unchanged by fracture. All quantities are SI. Physical seconds are not game ticks. No imported game code; the visual projection has no feedback on the state.

## 2. Equations

Reference positions X_i, actual positions x_i = X_i + u_i, lumped masses m_i. Fixed nodes have zero displacement and velocity. Forces are obtained from the negative gradient of elastic/contact potentials; gravity and constant nodal loads are external. Damping rate gamma (s^-1) produces -gamma m_i v_i. Axial bar reference length L = |X_b-X_a|, current length l = |x_b-x_a| and current unit vector n = (x_b-x_a)/l:

    epsilon = (l-L)/L
    sigma = E epsilon
    N = EA epsilon
    U_ax = EA/(2L) (l-L)^2
    F_a = N n ; F_b = -N n

E (Pa) and cross-sectional area A (m²) remain constant. This is a linear axial constitutive law with geometrically nonlinear kinematics: exact finite rigid rotations induce no strain, but large material strain is not calibrated to a real constitutive model. Near collapse (l < 10^-4 L) the step is rejected. No plasticity, buckling criterion, Poisson effect, shear, torsion, volume mesh or damage gradient.

### Discrete bending

Triples a,b,c must reference two existing adjacent bars and have straight, consistently oriented reference geometry. Let t1 = (x_b-x_a)/l1, t2 = (x_c-x_b)/l2, c = t1·t2. The effective coefficient B is in joules (not Young's modulus or EI):

    U_b = B (1-c) = B(1-cos(theta))
    g1 = -B/l1 (t2-c t1)
    g2 = -B/l2 (t1-c t2)
    F_a=g1, F_b=g2-g1, F_c=-g2

For small angles U_b ~ B theta²/2. If a separate continuum beam approximation is justified, B can be chosen using EI/representative length; no automatic conversion is provided. Bending remains a discrete angular potential; it does not represent a full beam/shell theory. The potential is bounded at a fully folded angle and cannot represent self-contact by itself. A hinge becomes inactive if either supporting bar breaks. Rigid rotations preserve both potentials. Internal forces conserve momentum and angular momentum in the continuous model with no supports or external forces; numerical tests measure the corresponding discrete conservation.

### Contacts

Explicitly supplied sphere pairs (node radii r_a,r_b >0) have overlap delta = max(0, r_a+r_b-l). For stiffness k_c (N/m), U_c = k_c delta²/2, force on a = -k_c delta n, on b = +k_c delta n. Fixed planes have an explicitly supplied unit normal n pointing into the admissible half-space and offset d (m). For a listed node, delta=max(0,r_i-(x_i·n-d)), force=+k_c delta n. Plane radius zero permits point contact. No tangential friction, adhesion, impact law, continuous collision detection or general mesh contact. No automatic broadphase; unlisted pairs do not interact. Penalty forces permit overlap. Explicit pair drift guard constrains relative movement to at most 20% of the smaller of radius sum and current separation before applying the extra timestep margin; penetration exceeding 95% of radius sum is rejected rather than crossing centres. Plane penetration is not rigidly constrained. A sufficiently large impact may require a smaller timestep, stronger penalty or a different model.

### Fracture

Optional tensileLimit and compressiveLimit (Pa) are separately configured; null means that direction has no rupture model, not infinite measured strength. If sigma > tensileLimit or -sigma > compressiveLimit at an accepted sample, the bar irreversibly fails. At initialization an already overstressed bar is marked broken at time zero. During stepping threshold crossing is only detected at the end of a substep; onset may be delayed and the threshold overshot. No root localization or strength claim beyond this model. Remove the potential of newly broken bars and newly disabled adjacent hinges from the mechanical subsystem; add the same removed energy to fractureLoss, without converting it into kinetic energy or heat. Nodes, masses, plane and pair contacts remain. No automatic material fragmentation, inventory mutation or healing. A missing rupture property must not be invented. `materialStructureBar` can supply nominal rupture thresholds only after the caller explicitly chooses a tensile, compressive or symmetric assumption.

## 3. Integration and balances

Velocity Verlet with symmetric exponential half damping: damp, half kick, drift, half kick from updated forces, damp, fracture. For constant external force within a call, work is F_ext dot delta_x. Damping loss equals removed kinetic energy at each exponential update. The current stiffness estimate uses axial tangent bound, hinge heuristic 12B/min(l1,l2)^2 per incident node and contact penalty stiffness even before contact; max step suggestion = min(config.maxStep, 0.2/sqrt(max nodal stiffness/mass), pair drift constraint). Accepted substeps have an additional 0.8 margin; options.maxStep can reduce the cap. A nonlinear stiffness change beyond the end-of-step estimate is rejected atomically; the caller can retry with a smaller interval/cap. These heuristics are not a general stability or convergence proof. Integrator is second order for smooth conservative systems at fixed steps; fracture/contact onset is nonsmooth and adaptive steps can alter that property. Explicit methods become costly for stiff real materials. Limits: 512 nodes, 2048 bars, 2048 hinges, 8192 explicit sphere pairs, 8 planes; at most 2048 substeps and 8,000,000 nominal topology work units per call (one unit per node/bar/hinge/pair/plane participant per substep, not CPU instructions). SI range checks also bound input quantities; reference lengths > 10^-12 m; state vector components within ±10^15. Minimum configured maxStep 10^-9 s. No guarantee of simulating every valid input at these caps.

    E = E_kin + E_ax + E_bend + E_contact
    residual = E - E_initial - W_external + dampingLoss + fractureLoss

Residual is visible, never normalized away, never credited as heat. Initial E includes pre-fracture elastic potential. Gravity is external work in this ledger, not also a stored gravitational potential. Fixed reactions = negative of unconstrained total nodal force; supports do no work. Report mass, momentum, angular momentum about the global origin, actual positions and velocities, individual bar stress/strain, hinge angles and active contacts. No guaranteed load-bearing certification: assess a particular imposed configuration and trajectory, not arbitrary future loads. Numerical values and units must be interpreted within the stated assumptions.

## 4. JavaScript API and transport

```js
import {HydrosStructure} from './index.js';
const world = new HydrosStructure({
  nodes: [
    {position:[-1,0,0], mass:1, fixed:true},
    {position:[0,0,0], mass:1, displacement:[0,-.05,0]},
    {position:[1,0,0], mass:1, fixed:true}
  ],
  bars:[{a:0,b:1,young:100,area:1,tensileLimit:10},
        {a:1,b:2,young:100,area:1,tensileLimit:10}],
  hinges:[{a:0,b:1,c:2,rigidity:3}],
  damping:.2, maxStep:.005
});
world.setLoad(1,[0,-2,0]);
const report=world.step(.1);
const saved=world.snapshot();
const copy=HydrosStructure.restore(JSON.parse(JSON.stringify(saved)));
```

`nodes` and `bars` required; `hinges`, `contactPairs`, `planes`, `gravity`, `damping`, `maxStep` optional. Node `position` and `mass` required; `displacement`, `velocity`, `load`, `radius`, `fixed` optional. Bars require `a,b,young,area`; optional thresholds. Hinge `a,b,c,rigidity`; pair `a,b,stiffness`; plane `normal,offset,stiffness,nodes` (unique movable node indices). Duplicate/self bars/pairs/hinges rejected. `setLoad(node,force)` changes only the load. `step(duration,{maxSubsteps,maxStep})` returns detached report or rejects without changing state. `report()`, `assert()`, `snapshot()` and static `restore(snapshot)`; detached data. Restore validates shape, fixed supports, bounds, initial energy, initial fractures, remaining thresholds and ledger sanity; not proof of authenticity of history. Snapshots are v1, separate from MECHANICS snapshots. No implicit migration across different constitutive models.

`createStructureProtocol()` local synchronous request/response; `structure-worker.js` browser module Worker. Send `{id,version:1,command,args}`; response `{id,version:1,ok,value}` or `{id,version:1,ok:false,error}`. Commands `capabilities`, `init` (config), `restore` (snapshot), `step` (duration,options), `setLoad` (node,force), `report`, `snapshot`, `assert`. Calls serialized by host. No authentication or remote transport implied.

### MATERIALS adapter

`materialStructureBar(registry, ref, {a,b,axis,area,length}, {fracture:'tension'})` returns a non-consuming descriptor with the pinned physicalRef, nominal properties and mass, explicit assumptions; possible `insufficient-data` / `unsupported`. fracture values `none` (default), `tension`, `compression`, `symmetric`. Aligned principal material axis must be mapped by host along the bar; no general tensor rotation. A declared scalar rupture value has no inherent tension/compression interpretation. The caller must distribute bar mass exactly once between nodes, ensure actual reference length equals length, retain material references externally and validate all other coefficients. Mass budget remains separate from descriptors. No inferred bending rigidity or contact stiffness. No automatic debit to MATTER.

## 5. Reproduction and limitations

`npm test`, `npm run benchmark:structure`, `npm run serve`, then `/lab/structure.html`. Five laboratory scenarios, separate module Worker. Analytical validation: rotated radial oscillator, 31 middle-node bending deflections, elastic equal-mass head-on impact, threshold timing with different timesteps; results CSV/JSON in `results/structure/`. The convergence of sampled peak penetration need not be monotone due to temporal sampling. Compare errors before making model claims. Benchmarks are synthetic and not a material calibration. No Lean certificate, no real-world structural safety assessment, no mobile performance claim. The Node Worker test and five scenario configurations run successfully; browser initialization is blocked by environment on HTTP and file URLs. No real ARKHÉ, MORPHOS or ZETA integration performed. Next: TRANSFORMATION atomic inventory and process constraints, then MULTIPHYSICS; fracture loss is not automatically heat.
