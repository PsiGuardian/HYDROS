# EQUILIBRIUM — measured validation and residual gates

Initial qualification source 5f32d7591f210ddb88cf9a72557ff1eeb7897a45. [452/452 native tests](https://github.com/PsiGuardian/HYDROS/actions/runs/46868225887) and [10/10 WASM/SIMD/worker tests, 4/4 dedicated native tests, benchmark](https://github.com/PsiGuardian/HYDROS/actions/runs/46868225765) passed. The dedicated native tests are a subset of the full native suite, not additional tests. First diagnostic fixture initially failed because it violated the anchor guard before axis guard; test initial orientation corrected, no guard changed.

## Diagnosis and mechanism
Historical uncorrected gait reproduces the failure at leg1, axis error 0.10009775750846091 rad, cap 0.1 rad, after 667 accepted samples and 14 completed steps. The passive velocity constraints lacked systematic removal of accumulated positional/orientation error. New bounded targets correct transverse anchor displacement and axis error (plus twist for sliders) inside reciprocal joint impulses and original force/torque caps. No direct pose assignment. Positive net two-body kinetic change per joint row pass is summed without negative offset and rounded upward to integer microjoules for each joint/actuation slice, debited from owner ledger. Includes positive changes of the full row, not exclusively bias work. Signed work stays in native impulseChangeJ; no double counting in externalChangeJ. Negative changes are not credited. This is a conservative discrete accounting convention, not a certificate of continuous-time energy conservation or exact actuator power. Joint reaction caps are distinct from commanded motor-effort caps. Insufficient budget rejects atomically. Serial WASM/SIMD and JS packed tests agree within tolerances; shared workers and residual early-exit not admitted for this mode.

Closed-loop four-ball-joint test reduces maximal anchor error below half of initial after 30 samples, preserves reciprocal momentum and reconciles ledger. Finite fixture evidence, not general closed-loop convergence.

## Geometry batch
Intel Xeon 6975P-C, Linux x64, Node 22.23.5. Ten interleaved calls after three warmups per mode, each sample advances 4 ms with the same equilibrium options and same physical state. All final states equal; initial constraint reports equal.

| Chains | Per-pair SAT ms | Batched SAT ms | CPU ms per-pair / batch |
|---:|---:|---:|---:|
| 1 | 6.068364 | 6.306458 | 11.9663 / 12.3765 |
| 2 | 9.684715 | 10.028116 | 18.0631 / 20.8434 |
| 4 | 16.002038 | 15.802751 | 31.1022 / 27.4978 |
| 8 | 28.638515 | 28.978077 | 37.2373 / 44.2254 |

No useful general speedup demonstrated. Batching independent current-pose SAT preserves pair ordering; swept scheduling and sequential correction remain independent. Native observations and feedback avoid repeated admission checks already executed by the observers. No isolated speed measurement for validation deduplication. No serialization or physical check removed.

## First endurance qualification
Same machine, SIMD/ACCELERATOR/CONTINUUM, 48 iterations, 4 ms feedback and two actuation slices. Explicit correction gain 0.1 per native substep, maximum targets 0.25 m/s and 2 rad/s. Original 16-step fixture uses 100 J initial actuator ledger; long targets use 40 m square floor, 2000 J ledger and existing steering. Native limits unchanged, including 0.1 rad axis cap, 0.02 m transverse gap cap, 300 N and 100 Nm joint reaction caps.

| Target | Correction | Accepted steps | Samples | Physical s | Elapsed s | Debit J | Correction J | Peak axis rad | Peak transverse gap m |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 16 | Off | 14 | 667 | 2.668 | 4.412087 | 45.636572 | 0 | 0.0998329669 | 0.0072797212 |
| 16 | On | 16 | 565 | 2.260 | 4.585524 | 46.319431 | 2.267111 | 0.0046081663 | 0.0009790251 |
| 64 | On | 64 | 2178 | 8.712 | 18.819761 | 195.501277 | 10.530900 | 0.0058312465 | 0.0009790251 |
| 256 | On | 235 | 7988 | 31.952 | 67.766698 | 707.711723 | 37.455630 | 0.0058312465 | 0.0009790251 |

16-step and 64-step targets completed. 256-step target stopped at 235 on swept resolution cap, not axis drift. End displacement x=6.447280382 m, lateral offset=0.229308892 m, heading=0.161176589 rad. Accepted state still within native controller envelope. Maximum measured closure 1.574e-14 J, momentum residual 8.989e-15 kg m/s, peak joint force 300.0000000000001 N (floating-point roundoff), peak torque 99.7993945 Nm. Correction debit 5.29% of total, positive row work 37.423631979 J and signed sum -103.995986512 J. Accounting closure is a numerical diagnostic, not a global accuracy bound. Real-time factor 0.4715 in 235-step run, still ~2.12x slower than real time. Corrected/unmodified trajectories differ; no direct speedup claim for stabilization.

## Follow-up and residual gates
Source 47654ef840cd45e0466736f75da43e54ca1607c8 adds conservative partition of sub-minimum time tails by shortening previous admitted interval; original 1e-8 s minimum retained, genuine finer resolution still refuses. Optional relaxationS provides fixed physical rate instead of gain/h, mutually exclusive with gain. Two new native regression tests for tail and sample refinement. [Follow-up qualification](https://github.com/PsiGuardian/HYDROS/actions/runs/46869012908), [full native suite](https://github.com/PsiGuardian/HYDROS/actions/runs/46869012423). These are separate from first endurance data; no claim of 256 completion until measured.

EQU-01–04 implemented and finite tests validated; EQU-05 finite closed loop and local error reduction, no general convergence proof; EQU-06 batched primitive current-position SAT only, no demonstrated general speed gain; EQU-07 redundant observation checks removed, transaction serialization and full validation remain; EQU-08 16 and 64 completed, initial 256 incomplete; no mobile or population endurance. No stable promotion or topology cap increase. HYDROS 1.1.1 remains official.

Reproduction: npm run build:nucleus; npm run test:nucleus-wasm; npm run benchmark:equilibrium.

## Follow-up confirmed: 247/256 steps
Source 47654ef840cd45e0466736f75da43e54ca1607c8, [native 454/454 tests](https://github.com/PsiGuardian/HYDROS/actions/runs/46869012423) and [qualification 10/10 WASM tests, 6/6 dedicated native tests](https://github.com/PsiGuardian/HYDROS/actions/runs/46869012908). The two new native regressions passed, including conservative tail repartition and the fixed physical relaxation-time comparison. Dedicated tests are included in the full native count. All listed prior benchmark workflows succeeded. AMD EPYC 9V74, Node 22.23.5, Linux x64; hardware differs from first qualification.
The 16 and 64 step trajectories reproduce the prior accepted physical results, including exact ledger totals, with zero tail repartitions. The extended 256 target advances to 247 completed steps in 8388 accepted samples (33.552 s physical), one tail repartition, then controller stalls on direction-envelope. The original lateral limit 0.25 m is exceeded by the measured 0.2504562110666871 m lateral displacement, with heading 0.12465003143789516 rad. The timing failure is overcome on this fixture; 256-step target remains incomplete. No thresholds relaxed.
Forward COM displacement 6.734367915891274 m, total debit 740.124811 J, correction debit 39.104536 J, positive row work 39.070901049 J, signed row work -108.972100963 J. Peak axis error 0.00583124645967538 rad, transverse gap 0.0009790251466449517 m; max native closure 1.574e-14 J, momentum residual 8.989e-15 kg m/s. Peak joint torque 99.7993945 Nm. Elapsed 77.167169653 s, CPU 79.200606 s, real-time factor 0.4347963. Time real not attained. Batching remains a neutral/negative optimization at eight chains (29.747954 ms per-pair vs 32.397861 ms grouped); exact state comparisons pass. No general convergence, arbitrary anatomy, population endurance or mobile claim. Next priority is heading/lateral control respecting existing envelope, not raising the cap. Physical relaxation time was qualified in a short two-resolution fixture, not the long gait; no extrapolation of that result.
