# HYDROS — PARSIMONIA I (candidat natif)

Objectif : la dépense de calcul doit suivre les phénomènes réellement présents,
non la dimension brute de la grille. Ne pas confondre homogénéité spatiale,
stationnarité, égalité d'états et indépendance causale. Réutiliser FLUIDS,
EFFICIENTIA, CAUSALITY, COMPILER et MULTISCALE selon leurs contrats existants.

| ID | État après I | Suite / critère de clôture |
|---|---|---|
| PAR-01 | Partiel | Densité et viscosité scalaires existantes ; vitesse commune et marqueur commun dans une boîte périodique sans solide. Étendre aux autres propriétés seulement avec une loi de référence admissible. |
| PAR-02 | Partiel | Représentation uniforme ou uniforme-avec-marqueur-dense ; pas encore de champ de perturbations épars. |
| PAR-03 | Partiel | Détection exacte du domaine entier. Développer une détection locale à coût borné. |
| PAR-04 | Ouvert | Fusion locale conservant masse, quantité de mouvement et flux aux interfaces ; quantifier le défaut d'énergie et de divergence. |
| PAR-05 | Ouvert | Subdivision dynamique locale, prolongement et restriction compatibles MAC. |
| PAR-06 | Partiel | Repos exact global, marqueur conservé, pas de balayage par pas ; pas de mise en sommeil locale approchée. |
| PAR-07 | Partiel | Réveil global par force explicite ; pas encore de perturbation localisée ni propagation entre blocs. |
| PAR-08 | Ouvert | Pression globale, corrections locales et flux cohérents entre niveaux ; ne jamais isoler arbitrairement une région incompressible. |
| PAR-09 | Partiel | Trois mises à jour scalaires, aucune projection dans le régime uniforme ; réutilisation du transport de marqueur. |
| PAR-10 | Partiel | Admission exacte, budget CFL et tests différentiels ; estimation d'erreur locale pour approximations encore ouverte. |
| PAR-11 | Partiel | Benchmark CPU et tableaux persistants, référence dense à calendrier égal, coût d'observation séparé ; tester le matériel mobile, les scènes mixtes et la mémoire pic. |
| PAR-12 | Ouvert | Inventaire des capacités existantes dans les autres moteurs puis extension seulement après qualification native. |

Prochain incrément : développer une hiérarchie géométrique de blocs qui
identifie les zones homogènes sans balayage global systématique, puis un
contrat de restriction/prolongement MAC avec tests de flux et de quantité
de mouvement. Une pression multirésolution est nécessaire avant une véritable
évolution physique locale. Ne pas confondre une compression de stockage avec
une accélération de la simulation. Les limites de FLUIDS 3D PROVISORIA et
COMPOSITIO restent ouvertes ; aucun changement des vendors ni publication.

## II — DIFFERENTIA: incremental status

| ID | Status after II | Remaining |
|---|---|---|
| PAR-01 | Partial | Uniform physical parameters and identical local velocity tuples identified. |
| PAR-02 | Partial | No sparse perturbation storage in heterogeneous states. |
| PAR-03 | Partial | Exact 4³ tiles and 6-neighbour guard; global classification still required. |
| PAR-04 | Open | Conservative coarse/fine restriction and flux matching. |
| PAR-05 | Open | Actual adaptive spatial subdivision and prolongation. |
| PAR-06 | Partial | Exact global rest and local zero-stencil reduction, no independent block clocks. |
| PAR-07 | Partial | Local eligibility recalculated after global pressure, no event-driven local wake. |
| PAR-08 | Partial | Exact global zero-RHS shortcut; multilevel pressure still open. |
| PAR-09 | Partial | Exact local stencils and zero-marker transport bypass. |
| PAR-10 | Partial | Differential equality tests; no approximate error estimator. |
| PAR-11 | Partial | Paired mixed-state benchmark, no target Android measurement or peak heap measurement. |
| PAR-12 | Open | Generalization to other subsystems after qualification. |

Next: reuse the existing FLUIDS 2D radix-2 Fourier kernel for periodic 3D
pressure, subject to a separate native qualification and explicit fallback for
obstacles/non-power-of-two grids. Then investigate multilevel pressure and
conservative sparse storage. No new vendor or publication. COMPOSITIO remains
open; the 3D capability is still PROVISORIA, not qualified production physics.

## III — PRESSURA: CODEX GEOMETRIA reference integration

Reference commit: `b288c389bd927fb71e5a3d2a111a3909df02c8df` (PsiGuardian/Le-Cartel). See `docs/FLUIDS.md` for implemented contracts. PAR-08 and PAR-10 advance: periodic spectral projection, exact axis separation, actual residual and real-arithmetic mass-norm error estimate. PAR-11 advances: paired end-to-end benchmark including setup/output and workspace bytes. PAR-09 advances: shared FFT kernel and lazy dimension-specific work arrays. PAR-04/05, approximate certificates with propagated errors, multilevel obstacle pressure and sparse state remain open. No new task IDs for existing work.

Next in dependency order: CORRECTIO (reuse of old pressure with true residual), CONVERGENTIA (compatible preconditioning with obstacles), conservative partition/reconstruction under AGGREGATIO/REDISTRIBUTIO/REFINATIO/DISPERSIO; then audit existing native causality/compiler/multiscale contracts before generalizing. ECONOMIA requires measured net benefit including detection, setup, invalidation and observation. Keep Origins dev.71 and historical COMPOSITIO qualification issues distinct. No vendor edit or publication.

## IV — MEMORIA SPECTRALIS

PAR-09 advances: reuse the same twiddle coefficient across independent groups
in each FFT stage, without additional persistent memory; bypass the 2D pressure
solve for exactly zero divergence. Reference: CODEX XXIX MEMORIA, XXXV SPECTRUM,
XLIV ECONOMIA. These are native fluid changes isolated from the unpublished
FINALISATIO vehicle candidate; do not identify their commits or versions as
equivalent. The historical COMPOSITIO failure is not addressed. The 3D preview
remains experimental, not integrated in Origins. CORRECTIO and CONVERGENTIA
for obstacle pressure, conservative AMR and sparse storage remain open.

## V — CORRECTIO

PAR-08/09/10 advance: previous pressure reuse with a true-residual admission,
unchanged graph operator, fused iteration loops and true-residual CG stopping.
PAR-11: benchmark includes construction, step reports and final restitution;
Jacobi was rejected on ECONOMIA grounds. PAR-04/05, multiresolution obstacles,
sparse storage, ORBITA vector quotient and local error budgets remain open.
Reference: CODEX XXXIV, XXIX, XXXVII, XXXVIII and XLIV. No new vendor or
Origins integration. Historical COMPOSITIO and general qualification remain open.

## VI — ORBITA

PAR-03/08/09 advance: exact unit-translation equivalence of the periodic MAC
pressure graph and current divergence, quotient solve using the existing CG,
full reconstruction and full-grid residual check. PAR-11: six paired scenarios
including two non-reducible controls. PAR-10 remains partial: no certified
floating-point error envelope or approximate symmetries. PAR-02/04/05 remain
open for sparse fields, conservative physical aggregation and adaptive meshes.
Vector rotation, stabilizers, local symmetry classes and DISPERSIO are not
implemented here. Next: geometry-key reuse or wider periodic translation
classes, then conservative aggregation, with net-cost checks under ECONOMIA.

## VII — VECTORIALIS (first increment)

PAR-03/08/09: exact repeated axis periods and instance-local geometric
eligibility cache, with fresh RHS admission every projection. PAR-11: nine
paired scenarios against VI, including a 3D periodic obstacle lattice.
PAR-10 remains partial. Rotations/reflections, oriented vector orbits,
conservative aggregation, unresolved internal motion, adaptive subdivision
and net-cost selection remain open (PAR-02/04/05/10/12). No Origins update.

## VIII — AGGREGATIO / RECONSTRUCTIO (first kernel increment)

PAR-02/08/09 advance: optional persistent compact iterative pressure, direct
sample, representative gradients and dense restitution only on demand or loss
of symmetry. PAR-11: exact comparative tests and paired CPU/memory benchmark;
CPU gain is variable, so retain explicit opt-in rather than automatic admission.
PAR-04/05 remain open: no physical volume merging or adaptive refinement.
Vector rotation, DISPERSIO and causal approximation remain open. No Origins
vendor update. Reference CODEX XX, XXIX, XLIV.

## IX — DISPERSIO (first moment kernel)

PAR-04/10/12 advance: immutable mass-weighted velocity moments, disjoint
fusion, kinetic decomposition and signed-permutation covariance under a
common affine map. PAR-11: paired dense/aggregate benchmark at identical
moment observables. PAR-02/05 remain open for spatial sparse storage and
adaptive conservative fluid evolution. No pressure/turbulence closure,
local physical merge admission, angular-momentum reconstruction or Origins
integration. See `docs/DISPERSIO.md`; CODEX XXI, XLIII, XV.1, XLI and XLIV.

## X — INTENSIFICATIO (reversible moment hierarchy)

PAR-02/03/04/05/10 advance: exact uniform octants, cached DISPERSIO moments,
local point replacement, exact collapse and reconstruction, non-destructive
RMS/individual-bound partition view. PAR-11: compare repeated dense scans
AND dense incremental raw moments; latter is faster in the benign test.
No physical adaptive flux, pressure coupling, approximate irreversible fusion,
or error propagation through physical time. Keep experimental and explicit.
See docs/INTENSIFICATIO.md. Next: economical local representation selection,
conservative interface flux contracts and physical error propagation.

## XI — ELECTIO (incremental centred dense moments and explicit selection)

PAR-02/09/10/11 advance: one authoritative exact sample field, dense chunk
moment index and existing exact octree; explicit conversion preserving all
samples; cost-horizon admission including conversion and margin. Cached
node/leaf counts avoid partition scans. Initial auto selection uses input
form; subsequent selection is caller-triggered with supplied costs. No
self-calibrating policy, packed octree node allocator, physical flux closure,
local time integration or FLUIDS MAC coupling. See docs/ELECTIO.md. Next:
conservative face-flux contracts and staggered restriction/prolongation,
then measure actual adaptive physical evolution and target memory/CPU.

## XII — FLUXUS (first prescribed moment transport contract)

PAR-04/09/10/11 advance: directed mass rates grouped by ordered pair,
proportional donor portions and synchronous conservative statistical mixing
using DISPERSIO. Independent raw-moment oracle and repeated-interface wall
benchmark. PAR-05/08/12 remain open for physical mesh refinement, MAC coupling
and complete adaptive fluid evolution. No physical flux calculation or
pressure closure; no local time scheduler. See docs/FLUXUS.md.

## XIII — fluidic AEQUILIBRIUM

PAR-04/07/09/10/11 advance: fixed-volume resistive pressure relaxation,
grouped geometric conductances, sparse FLUXUS transactions and exact computed
zero-gradient interface caching with incident wake propagation. Native
targeted campaign 103/103; same-law full-scan reference agrees. Precision
refusal at the propagating small-flux front blocks long evolution. Next:
conservative residual/precision handling, then physical pressure work,
reconstruction, adaptive interfaces and measured FLUIDS coupling. No
inertial pressure solver or stable release qualification.

## XIV — RESIDUUM (exact dyadic reference)

PAR-04/07/10/11 advance: exact binary64 contribution accumulator, funded
paired transport with exact mass weights per immutable DISPERSIO distribution,
optional reference mode in AEQUILIBRIUM. Six new tests, 109 native targeted
checks pass. Step-18 refusal reproduced in standard mode, reference completes
256 steps with exact closed basis balances. Reference is 2.33x slower over the
common 12-step benchmark and grows source-basis support; keep opt-in.
Pressure/rate arithmetic remains rounded. Next: exact-equivalent basis
compaction, economical adaptive residual storage, local error budgets and
TEMPORIS only on qualified contracts. See docs/RESIDUUM.md.

## XIV continuation — RESIDUUM II / COMPENSATIO

RES-04/05/09 and PAR-10/11 advance: exact statistical class equivalence,
bounded scoped interning, cached mass projection and single-basis exact
splits. 114 native targeted checks pass. Same 256-step scenario now
1521.739 -> 128.847 CPU ms and 3964 -> 128 entries; three-class case also
benefits. Distinct-class case has no entry reduction. Global exact class
weights preserved, local tick-apportionment differences possible. No
microscopic source identity or full field certificate in compact mode.
Next: compact dyadic arithmetic and controlled promotion/demotion,
gradient/product residuals and observational range safety before TEMPORIS.
See docs/COMPENSATIO.md.

### RESIDUUM III — compact storage

PAR-02/10/11 advance: direct single-basis storage and shorter exact
bit-length conversion, 117 targeted native checks, exact per-cell class
weights versus 1.5.12 in the benchmark. Homogeneous CPU median
110.669 -> 60.471 ms. No significant gain for distinct populations.
Next: evaluate compensated pressure gradients and product residuals,
then economic precision selection; TEMPORIS remains a separate stage.
See docs/QUALIFICATION-RESIDUUM-III.md.

### RESIDUUM IV–VII — GRADIENTIA / ADAPTATIO / COMPACTIO / OPERATIO

Experimental exact pressure gradients, prepared ratios, signed request
carry, compact mass storage and direct dyadic operations. 153 targeted
native checks pass; matched 65536-cell case preserves exact class weights
and requests but does not establish lower CPU. Candidate only, full final
qualification open; historical COMPOSITIO RSL-04/05 failure reproduced.
See docs/QUALIFICATION-RESIDUUM-VII.md and the preceding IV–VI reports.

### RESIDUUM VIII — ECONOMIA

ADP-04/05/10: canonical codec fast path, immutable multibasis map reuse,
active-order and denominator conversion caches. Exact matched benchmarks
show 27.31% dense CPU reduction at 65536 cells against OPERATIO, with
little retained-memory change. 156 targeted native tests pass. RSL-04/05
remains unresolved; no changed limit or test, no release promotion.
See docs/QUALIFICATION-RESIDUUM-VIII.md.
