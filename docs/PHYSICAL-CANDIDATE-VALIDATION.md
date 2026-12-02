# Physical programme — candidate validation record

Validated source commit: 49de0c58102dfe86706eb44026b9036fd67388ec. Native tests: 338 passed, zero failed, cancelled or skipped, duration 3501 ms. https://github.com/PsiGuardian/HYDROS/actions/runs/46833815395

Benchmark run: https://github.com/PsiGuardian/HYDROS/actions/runs/46833815453. Node v22.23.5, Linux x64, Intel Xeon 6973P-C. Sparse contact benchmark: ten measurements after three warmups. Physical-world benchmark: five measurements after two warmups, same initial state and output schedule. Elapsed times include public API overhead. Process RSS is not incremental allocation or peak memory. No general population speedup or real-time guarantee.

| Bodies | Exhaustive pairs | Sweep checks | Mean elapsed ms | RSS bytes |
|---:|---:|---:|---:|---:|
| 128 | 8128 | 190 | 0.4376073 | 58556416 |
| 512 | 130816 | 2296 | 1.5801994 | 61829120 |
| 2048 | 2096128 | 33760 | 2.6097862 | 72712192 |
| 4096 | 8386560 | 133056 | 7.5318954 | 101285888 |

| Bodies | Adaptive elapsed ms | Numeric elapsed ms | Adaptive CPU ms | Numeric CPU ms | Adaptive RSS bytes | Numeric RSS bytes | Mechanical states identical |
|---:|---:|---:|---:|---:|---:|---:|---|
| 16 | 0.475019 | 8.161524 | 0.6936 | 17.7426 | 58949632 | 67743744 | yes |
| 64 | 1.024425 | 22.462997 | 1.3336 | 30.9972 | 69718016 | 81514496 | yes |
| 256 | 3.432564 | 86.313360 | 3.9744 | 98.4006 | 82096128 | 105549824 | yes |

## Acceptance and outstanding gates

The integrated fixture validates local extraction, constituent transfer, mixture deposition, prescribed stone carry, elementary stacking, mass binding, refusal and replay. A separate fixture tests homogeneous mixture transfer and the material-derived axial bond; it does not demonstrate a complete mechanically bonded wall under a combined construction and load/failure experiment. Native tests verify supported models, not arbitrary physical validity.

All ten roadmap milestones have reduced candidate implementations or reference operators. Do not equate this with completion of the stable releases. Outstanding: robust CCD and contact persistence, general rotational geometry and load convergence; dynamic grasp and moving tools; true volumetric terrain and remeshing; calibrated constitutive and bonding laws including binder inertia and drying; resolved hydraulics and thermophase coupling; dynamic general joints, cutting/abrasion and physical mechanisms; local wake/sleep of loaded structures and adaptive error bounds; durable cross-domain coordination, end-to-end combined validation and consumer migration. Preserve physiological and historical ports. No version bump or tag.
