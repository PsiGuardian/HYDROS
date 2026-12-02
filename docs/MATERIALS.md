# HYDROS 0.5.0 — MATERIALS / port v1

## Scope and authority

An empty extensible physical registry, not a catalog of recipes or a factory. Registering a description, evaluating a mixture, or planning a mass never creates material, reserves stock, or certifies feasibility. The existing MATTER v1, MECHANICS, FLUIDS and THERMOS implementations are unchanged. Registering `measured` is a declaration by the host, not evidence that HYDROS performed a measurement or verified its authenticity. No visual properties or sprite code are accepted in the physical registry. MORPHOS owns visual descriptions and references physical entries by `{id,revision}`. The exact original R1 archive was checked against its 15-file SHA-256 manifest; the material/data/authority/coupling/acceptance contracts were reviewed. See COUPLING.md.

## API

```js
import {HydrosMaterials, materialBar, materialThermal} from './index.js';
const registry = new HydrosMaterials(); // empty
const provenance = {kind:'lab', source:'synthetic example, not calibrated'};
const property = value => ({value, status:'estimated', source:provenance.source});
registry.registerSubstance({id:'lab:a', revision:1, provenance, properties:{
  density:property(1000), heatCapacity:property(100),
  conductivity:property(2), young:property(100)
}});
registry.registerSubstance({id:'lab:b', revision:1, provenance, properties:{
  density:property(3000), heatCapacity:property(300),
  conductivity:property(8), young:property(400)
}});
registry.registerComposite({id:'lab:mixture', revision:1, provenance,
  parts:[{ref:{id:'lab:a',revision:1},massPpm:250000},
         {ref:{id:'lab:b',revision:1},massPpm:750000}],
  arrangement:{kind:'laminate',axis:0}
});
const ref={id:'lab:mixture',revision:1};
console.log(registry.evaluate(ref));
console.log(registry.planMass(ref,100)); // 25 g + 75 g, no inventory mutation
const thermal=materialThermal(registry,ref,{axis:1});
const bar=materialBar(registry,ref,{a:0,b:1,axis:0,length:1,area:.01});
const restored=HydrosMaterials.restore(JSON.parse(JSON.stringify(registry.snapshot())));
```

`registerSubstance`, `registerComposite` return detached normalized descriptors. Each id has revisions 1,2,..., contiguous; a revision can never be overwritten, removed or mutated in place. A composite pins exact component revisions; it does not change when a constituent receives a new revision. `latest(id)` is a convenience for UI, not a persistent reference. `get(ref)`, `list()`, `evaluate(ref)`, `planMass(ref,massG)`, `snapshot()` are detached, read-only operations. `importReferenceMaterials(registry)` imports the four illustrative MATTER constants under `legacy:*` explicitly, only if none conflict and capacity is sufficient; it does not seed a new registry automatically. It does not import historical hardness as rupture stress, since those quantities are different.

JSON snapshot `{schemaVersion:1, entries:[...]}` contains normalized source descriptors in registration order. Restore validates all descriptors and reconstructs derived data, rejecting missing references, forward references, cycles and bad fractions. The graph is acyclic by construction: only existing revisions may be used. Snapshot verification is consistency, not authentication. No arbitrary code or external URLs are executed. `createMaterialsProtocol()` provides synchronous request/response messages `{id,version:1,command,args}` and `{id,version:1,ok,value}` or `{id,version:1,ok:false,error}`. Commands: `capabilities`, `init`, `restore(snapshot)`, `registerSubstance(descriptor)`, `registerComposite(descriptor)`, `importReferences`, `get(ref)`, `latest(id)`, `list`, `evaluate(ref)`, `planMass(ref,massG)`, `bar(ref,geometry)`, `thermal(ref,options)`, `snapshot`. Parentheses denote fields of `args` rather than positional arguments. Restore replaces state only after validation; failed mutation leaves existing registry unchanged. Host controls transport, persistence, authentication and permissions; no remote service.

## Property schema

All quantities in SI. Missing properties and explicit `null` both normalize to `null` (unknown). Scalar record `{value,lower?,upper?,status:'measured'|'estimated',source}`. Missing endpoints mean point input; that does not imply zero real-world uncertainty. Input interval must contain nominal value. Source is a bounded text label. `provenance:{kind,source}` is required for every revision. For `conductivity` and `young` only, alternative `{axes:[recordOrNull,recordOrNull,recordOrNull]}` means principal X/Y/Z directions of the material frame. No inference of off-axis properties, general elastic tensor, shear or Poisson coupling. The host must align the geometry to the supplied frame; no arbitrary orientation support. Composite children in laminate calculations are assumed aligned in the same frame. The property vocabulary is versioned and currently finite, but the registry of substances and combinations is open.

| Property | SI unit | Input domain |
|---|---|---|
| density | kg/m³ | 1e-12 to 1e15 |
| heatCapacity | J/(kg·K) | 1e-12 to 1e15 |
| conductivity | W/(m·K) | 0 to 1e15 |
| young | Pa | 1e-12 to 1e15 |
| friction | dimensionless | 0 to 100 |
| ruptureStress | Pa | 0 to 1e15 |
| porosity | dimensionless | 0 to 1 |
| permeability | m² | 0 to 1e15 |
| meltingTemperature | K | 0 to 1e15 |
| combustionEnergy | J/kg | 0 to 1e15 |

Numerical bounds are defensive design limits, not empirically plausible ranges for all substances. The last six properties are declared metadata, not used to infer failure, phase change or other physics. Composite values for them remain unknown. Unknown architecture permits only the explicitly idealized density and heat capacity estimates, not stiffness or conductivity. No chemical reaction, excess volume, added voids or phase change model. Density inputs refer to the bulk material represented by that revision; porosity metadata is not used to modify density again.

## Models

Positive mass fractions `w_i=massPpm_i/1e6` sum exactly to one in integer representation. Each entry has 2..32 distinct component references. Under additive volumes and no reaction or additional voids:

- specific volume `v=Σ w_i/ρ_i`, effective density `ρ=1/v`;
- volume fraction `φ_i=(w_i/ρ_i)/v` (not the same as mass fraction);
- specific heat `c=Σ w_i c_i`, for sensible heat with constant coefficients.

Ideal aligned laminate conduction, normal axis: `k=1/Σ(φ_i/k_i)` (zero if any positive-volume layer has zero conductivity). Parallel axes: `k=Σ φ_i k_i`. Young modulus uses the corresponding one-dimensional iso-stress (Reuss) and iso-strain (Voigt) idealizations. These are engineering estimates, not a full anisotropic elasticity law, not a proof of laminate strength and not automatically bounds for arbitrary geometries. Missing required property or density yields null. All derived properties are `estimated`, even from measured constituent inputs. Their source identifies the formula; exact input provenance is in the pinned dependency graph. Derived properties are recomputed, not externally supplied by clients.

Uncertainty: nominal values use the nominal inputs. Density interval evaluates the monotone formula at all lower and upper densities. Heat capacity uses mass-weighted endpoints. With point densities, parallel/series endpoints use fixed volume fractions and constituent endpoints. With non-point densities, use the (possibly very loose) convex hull of constituent endpoint values for the directional mixture. These sensitivity envelopes assume the stated mixing model; they are not confidence intervals and are computed in IEEE-754 without outward rounding or formal certificate. They do not account for model error. A non-point estimate is not an empirically validated uncertainty distribution.

## Exact mass planning

Each registered composite recursively expands into substance revisions. Fractions are multiplied and aggregated with `BigInt` on common denominator `1000000^depth`; an integer equality checks that the numerator sum equals that denominator. Repeated leaf references along different paths are merged. For requested integer mass G, each constituent must be an integer number of grams. Otherwise return `insufficient-granularity`, without rounding. A valid plan returns `status:'ok', massG, parts:[{ref,massG}], inventoryCommitted:false` and exact integer mass sum. This is a bill of materials, not a reservation, available-quantity check or fabrication transaction; even a successful plan for a material with all properties unknown does not imply physical feasibility. A future transaction needs source stock IDs, availability, revision checks, outputs/waste, energy, atomic commit and idempotence. No automatic MATTER ledger migration or transfer is done here.

Limits: 4096 total revisions, 32 direct constituents, depth 12, 256 distinct leaf revisions per composite, mass ≤1e12 g. IDs ASCII `[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}`; label ≤128 characters, provenance source ≤256. No hidden mandatory material names.

## Solver adapters

`materialCoefficients(registry,ref,axis)` returns selected scalar properties and missing list. `materialBar` needs density and Young along an explicitly specified principal axis, area m², reference length m, node indices. Mass `ρAL` and bar descriptor are non-consuming; caller distributes mass once, aligns nodes, and does not count an existing stock again. `materialThermal` needs density, specific heat and selected conductivity; it refuses out-of-domain THERMOS v1 coefficients. THERMOS currently accepts only a scalar conductivity per cell: using a directional value is explicitly labelled an isotropic approximation, not an anisotropic solver. No direct FLUIDS material adapter; viscosity and fluid constitutive properties are not derived in this version. All adapters are pure descriptions. A missing required property gives `insufficient-data`; unsupported coefficient domain gives `unsupported`. Geometry errors reject input. Successful descriptors do not authorize any fabrication.

## Validation and limitations

`npm test` and `npm run benchmark:materials`. Tests include immutable revision pinning, unknown propagation, axis-specific mixing, zero conductivity, intervals, exact nested mass, rejection atomicity, restore and actual MECHANICS/THERMOS calls. Benchmark: 99 composition ratios between two synthetic solids, 594 comparisons against closed forms, 99 exact integer mass plans, 101 descriptors restored, and a 4096-entry capacity run. Measured errors reflect floating-point arithmetic under the ideal equations, not accuracy against real-world material measurements. Raw outputs in `results/materials/`. The laboratory (`lab/materials.html`) is a two-component preview and JSON registry editor; the API permits up to 32 direct constituents and nesting. Browser interaction and smartphone performance not verified unless explicitly documented in results. No Lean compilation, no external calibrated material database, no chemical physics or transaction ledger, no changes to other frameworks.
