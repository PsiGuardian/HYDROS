# PERPETUITAS — measured validation and residual gates

Source 31d9fc0f26a7161522befb743c1d5206c14cee91. [Native suite 459/459](https://github.com/PsiGuardian/HYDROS/actions/runs/46872884600), [first complete qualification](https://github.com/PsiGuardian/HYDROS/actions/runs/46872884633), 11/11 dedicated WASM tests and 5/5 dedicated native tests (the latter are included in the native suite). Initial CI caught an admissible rejection-test value and an out-of-range floor half-dimension of 250 m; corrected the test to 0.021 m support offset (above configured 0.02 cap), and floor half-dimension to 100 m, without relaxing any guard. Historical stable release remains 1.1.1.

## Controller and work
Optional continuous stride rate-limited update before landing, measured reaction-force feedback to stance and double-support lift motor targets, predicted lateral-envelope recovery using existing bounded attempt budget. No world force, teleportation or imposed pose. All commands pass native CINEMATICA funding. Original direction guard 0.25 m lateral, 0.5 rad heading; existing joint and collision limits unchanged. Existing mode remains default. Trial parameters: nominal stride .025 m, bias .012 m, heading gain .08 m/rad, lateral gain .3, velocity gain .02 s, stride rate .15 m/s, support gain .00002 m/N, support offset .001 m, anticipation .08 s, recovery fraction .85. These are experimental fixture tuning values, not universal constants. Relaxation time .012 s, correction caps .25 m/s and 2 rad/s. Cache enabled. Explicit finite 200 m square floor and 50000 J initial ledger in benchmarks.

## Short gait, refinement and perturbation
AMD EPYC 9V74, Linux x64, Node 22.23.5. Physical time relaxation constant unchanged; 48 iterations and two actuation slices. Lateral perturbation is an initial velocity of +.04 m/s on all mobile bodies; no external force during simulation.
| Mode | Sample ms | Steps | Physical s | Elapsed s | Debit J | Correction J | Peak axis rad | Peak transverse gap m | Peak lateral m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Legacy steering, time law | 4 | 7/16 | 2.568 | 6.141742 | 33.701847 | .691024 | .0068417596 | .0009797997 | .0588633818 |
| Continuous | 4 | 16/16 | 2.276 | 5.723686 | 45.271732 | .840868 | .0050519834 | .0009824370 | .0655688719 |
| Continuous | 2 | 16/16 | 2.250 | 7.505803 | 38.970537 | .964956 | .0047744562 | .0005607217 | .0565165536 |
| Continuous, perturbed | 4 | 16/16 | 2.224 | 5.680163 | 44.329666 | .789596 | .0042246447 | .0009841057 | .0575143444 |

Refined trajectories and debit differ; no convergence proof. Perturbed run completed without recovery entries; demonstrates finite disturbance tolerance, not recovery from a fall. Legacy steering with time law stops at phase-timeout. Continuous 16-step trials have no recovery entry. Maximum momentum and closure residuals in short tests below 1.4e-14 in respective SI units. No real-time achievement.

## Kinetic work cache
Exact per-solve kinetic memoization in serial packed kernels; invalidated on every modifying row unless immediately recomputed. Repeated state, receipt and constraint equality tested for JS, WASM and SIMD. No change in positive row accounting, no reuse across substeps. Timed same-process interleaved calls (10 per mode, 3 warmups), 4 ms physical samples, same 48-iteration budget:
| Chains | No cache ms | Cache ms |
|---:|---:|---:|
| 1 | 10.543982 | 10.070035 |
| 2 | 14.351887 | 15.163796 |
| 4 | 23.232620 | 22.754160 |
| 8 | 41.064892 | 40.624375 |
Limited and inconsistent speed benefit. Option remains off by default. Not a real-time solution.

## Long horizon
Three independent target jobs 256/1024/4096 each complete only 23 steps in 1362 samples (5.448 s physical). Same accepted terminal state/ledger in all three, reason swing-clearance-lost, four recovery entries. Peak axis .0055307353468 rad, peak gap .00109173659184 m, peak lateral .221952540134 m, peak heading .391187607417 rad, debit 81.450954 J, correction 1.512462 J. Terminal COM forward .607325530166 m, lateral .194656244399 m, heading .381678305697 rad. Max closure 1.299e-14 J, momentum residual 1.481e-14 kg m/s. Wall time 8.8693 s (256, AMD EPYC 9V74), 6.3504 s (1024, AMD EPYC 9V45), 8.1525 s (4096, Intel Xeon 6975P-C). Compare performance only within matching hardware/fixture. Target failure is a reported outcome, not test success. 

## Ablation
Source 3deb8235cb14e76b70f43e6afe8139f48fb2088a, [qualification with ablations](https://github.com/PsiGuardian/HYDROS/actions/runs/46873309916). 256 target, same floor and ledger, same 4 ms sample, unchanged guards. Historical steering uses original gains, continuous/stride-only uses new gains; stride-only disables support feedback and anticipation together. Thus these are configuration comparisons, not a fully factorial isolation of all gains. 
| Variant | Law | Steps | Physical s | Peak lateral m | Peak axis rad | Reason |
|---|---|---:|---:|---:|---:|---|
| Legacy | gain .1 | 247 | 33.552 | .2504562111 | .0058312465 | direction-envelope |
| Continuous | gain .1 | 102 | 13.500 | .2463532187 | .0037418482 | predicted-lateral-envelope |
| Stride only | gain .1 | 100 | 13.200 | .2503366878 | .0038963200 | direction-envelope |
| Stride only | relaxation .012 s | 91 | 13.700 | .1335300119 | .0058698024 | phase-timeout |
| Continuous | relaxation .012 s | 23 | 5.448 | .2219525401 | .0055307353 | swing-clearance-lost |

Legacy gain trajectory reproduces EQUILIBRIUM exactly (8388 samples, 740.124811 J total, 39.104536 J correction, same terminal direction); cache does not alter it. No candidate exceeds this endurance. Do not select or promote the new controller based solely on a successful short trajectory. Improvement in local geometric error is insufficient to guarantee whole-body control.

## Ensemble
perpetuitasEnsemblePort v1 synchronizes 1–8 isolated worlds; same tick, time and sample duration required; no shared mechanics or cross-world collisions. Sequential execution with atomic aggregate refusal on a thrown member operation. Two members (one perturbed) complete 16 steps each, common 569 samples, 2.276 physical s, 12.717157 s wall, total debit 91.314765 J. No collective interacting-world endurance or parallel speed claim.

## Qualification decisions
PER-01/02 continuous feedback implemented, finite short tests pass, long-endurance regression. PER-03 bounded load feedback implemented; no general gait stability. PER-04 anticipated recovery implemented, failed long campaign after repeated recovery; perturbation tolerance in finite short case only. PER-05 physical-time relaxation exercised at two sample resolutions, no convergence/endurance proof. PER-06 exact memoization tested, mixed speed. PER-07 targets executed and all incomplete; historical 247 still best. PER-08 two isolated members tested; common physical world still open. Keep original controller and gain as reference, no default change, no increase in capacity or physical thresholds, no release promotion. Next priority contact clearance and phase recovery diagnostics, control of lateral velocity with bounded physically realizable lateral/heading actuation, then fixed-time relaxation retuning and interacting-world controller. 
Reproduce: npm run build:nucleus; npm run test:nucleus-wasm; npm run benchmark:perpetuitas -- short; npm run benchmark:perpetuitas -- 256; npm run benchmark:perpetuitas -- 1024; npm run benchmark:perpetuitas -- 4096; npm run benchmark:perpetuitas -- ablate-legacy-gain (other ablations in workflow).
