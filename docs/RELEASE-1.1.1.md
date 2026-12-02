# HYDROS 1.1.1 — CONTACT corrective distribution

The existing stable 1.1.0 bounded isolated-contact scope remains stable. This distribution includes experimental opt-in native APIs developed since v1.1.0: linearCCDPort, persistentWorldPort v2, continuousWorldPort v1, hybridWorldPort v3, convexContactPort v1, convexHybridWorldPort v4, convexPhysicalWorldPort v2, physicalObservationPort v1 and physicalObservationPortV2. These are not promoted to a universal stable dynamic solver. No historical state migration or consumer validation is asserted.

## Validation
Source commit cf4486030e4abfc0f2eca51b5fa1a8c2a79a4af7: 380 native tests passed, zero failures or skips: https://github.com/PsiGuardian/HYDROS/actions/runs/46839284840
Physical benchmarks: https://github.com/PsiGuardian/HYDROS/actions/runs/46839284620
Convex fixtures include tilted face clipping, supported three-body stack, overhang tipping onset, coupled symmetric inelastic sphere impact, thin wall sweep, full inertia, authoritative mass/volume binding and checkpoint replay. The release gate reruns native tests and all three physical benchmarks.

## Convex benchmark baseline
Node 22.23.5, Linux x64, AMD EPYC 9V74, five calls from same initial state after two warmups, simulated interval 5 ms, 32 iterations, skin 1 mm. Supported layout adds a fixed floor. Elapsed includes preparation/serialization. RSS is process-wide, not peak or incremental allocation.

| Mobile bodies | Sparse mean ms | Supported mean ms | Sparse work | Supported work |
|---:|---:|---:|---:|---:|
| 8 | 2.198 | 15.347 | 463 | 9608 |
| 32 | 6.299 | 51.268 | 7999 | 44816 |
| 64 | 9.594 | 100.003 | 32383 | 106096 |

No real-time or general acceleration claim; loaded scenes remain expensive. Swept bounding sphere rejection avoids SAT for sufficiently distant pairs but pair scanning remains quadratic. This benchmark does not measure a before/after speedup.

## Remaining gates
Full collapse trajectories, long-duration stacks, slope/friction convergence, general coupled simultaneous restitution, robust feature transitions, conservative exact rotational CCD, dense performance and independent validation remain open. No arbitrary nonconvex geometry. Material-linked convex bodies cannot change volume or remesh yet. Body position is world centre of mass; local source vertex coordinates require subtracting shapeCentreOfMassLocalM before orientation. PHYSICAL WORLD v1 and observation v1 remain available; v2 consumers must explicitly opt in and validate. No other framework is changed; external pins require integration maintainer synchronization. Physiological contracts retained. Do not use experimental models for safety-critical engineering.

See [convex world and observation v2](CONVEX-PHYSICAL-WORLD-v2.md), [convex hybrid](CONVEX-HYBRID.md), [backlog](PHYSICAL-BACKLOG.md).
