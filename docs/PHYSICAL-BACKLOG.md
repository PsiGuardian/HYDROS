# HYDROS — Backlog après 1.1.0 CONTACT

Base : tag v1.1.0, commit 8d496f91dce407841ceece52226e3d1e3fcb6f5d. Les primitives isolées sont stables dans leur domaine ; les ports avancés restent expérimentaux. Ce backlog opérationnel est dérivé des critères existants, sans renumérotation ni calendrier ARKHÉ. Les identifiants, priorités et regroupements sont des propositions de travail. Aucun item n’est déclaré achevé par la présence d’un prototype. P0 : blocage scientifique ou d’intégrité ; P1 : capacité nécessaire ; P2 : performance/outillage. Les critères sont des conditions d’acceptation à quantifier avant chaque livraison.

## CONTACT — consolidation 1.1.x

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| C-01 | P0 | Détection continue des collisions (CCD), temps d’impact et sous-pas adaptatifs | Projectile rapide, obstacle mince, collisions rasantes ; aucun franchissement non signalé dans le domaine admis. |
| C-02 | P0 | Manifolds persistants, contacts arête-arête et appariement des points | Contacts orientés, conservation du moment cinétique, continuité des forces et tests géométriques dégénérés. |
| C-03 | P0 | Solveur de contraintes couplées : frottements statique/dynamique, restitution et réactions | Pente sous seuil de Coulomb, glissement au-delà, impacts multiples, résidus de complémentarité et d’énergie. |
| C-04 | P0 | Convergence des empilements, basculements et corrections de pénétration | Charges, perturbations, raffinement du pas et des itérations ; correction numérique explicitement séparée. |
| C-05 | P1 | Formes convexes génériques et tenseurs d’inertie physiques | Références analytiques puis formes non sphériques ; masse, centre de gravité et inertie cohérents. |

## MANIPULATION — 1.2.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| M-01 | P0 | Contraintes dynamiques de préhension et attachement temporaire avec réactions réciproques | Maintien et lâcher sous gravité, surcharge, glissement et perte de prise. |
| M-02 | P0 | Coupler forces/couples, manipulateur et corps au même temps physique | Travail réel, réactions et énergie mesurés ; aucun transport instantané déguisé. |
| M-03 | P1 | Pousser, tirer, tourner, porter et déposer avec géométrie balayée | Obstacles mobiles, chemin bloqué, limites de portée et d’effort, refus atomique. |
| M-04 | P1 | Contacts d’outil et autorité sur l’effort appliqué | Point d’application admissible, levier, couple maximal, absence d’effort à distance non déclaré. |

## TERRAIN — 1.3.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| T-01 | P0 | Terrain volumique mutable et index spatial, identité des stocks locaux | Volumes occupés, matière finie, cohérence du relief après modification. |
| T-02 | P0 | Excavation et dépôt conservatifs avec résistance et travail | Débit exact par constituant, géométrie modifiée, refus si accès, force ou réserve insuffisante. |
| T-03 | P1 | Fragmentation du terrain, conversion stock/corps et remeshing | Masse, volume, centre de masse et inertie ; conservation et déchets explicites. |
| T-04 | P1 | Relief, cavités, canaux et stabilité granulaire | Talus, bassin, remplissage, effondrement dans le modèle choisi ; limites de résolution. |

## CONSTITUTIVE — 1.4.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| K-01 | P0 | Lois constitutives extensibles et versionnées avec provenance et domaine de calibration | Invariance au nom du matériau, refus des coefficients inconnus, incertitudes explicites. |
| K-02 | P0 | Liaison matériau-mécanique : masse du liant, cohésion, cisaillement, compression, flexion | Inertie et gravité du liant comptées ; essais traction/cisaillement avec rupture. |
| K-03 | P1 | Absorption, plasticité, compaction, adhérence, dissolution et séparation | Lois déclarées, transferts conservatifs, travail et propriétés résultantes vérifiés. |
| K-04 | P1 | Évolution réversible/irréversible des propriétés et couplage humidité/température | Cycles de charge et séchage, pas de durcissement arbitraire par nom ou minuteur. |

## HYDRAULICS — 1.5.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| H-01 | P0 | Surfaces libres, gravité et pression avec volumes finis et frontières évolutives | Hydrostatique, fronts mouillé/sec, non-négativité et convergence. |
| H-02 | P1 | Récipients mobiles : collecte, remplissage, vidange, débordement et versement | Flux suivant géométrie et orientation, conservation de l’eau. |
| H-03 | P1 | Canaux, bassins, écoulements et obstacles modifiés par TERRAIN | Changement de chemin d’écoulement après excavation, débits et pertes mesurés. |
| H-04 | P1 | Infiltration spatiale et couplage sol-liquide | Pression, perméabilité, saturation, capillarité si modélisée ; bilan de masse et raffinement. |

## THERMOPHASE — 1.6.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| P-01 | P0 | Enthalpie et température locales dans le domaine matériel unifié | Chaleur sensible et latente, échanges conservatifs, pas de double budget. |
| P-02 | P0 | Cinétique de changement de phase et transport des phases | Fusion, solidification, évaporation, condensation ; masse de vapeur, énergie et domaine de pression. |
| P-03 | P1 | Séchage, réhumidification et propriétés mécaniques évolutives | Liaisons actives réévaluées avec énergie stockée/rupture, sans minuterie arbitraire. |
| P-04 | P1 | Couplage THERMOS/FLUIDS/STRUCTURE et validation thermique | Références analytiques, flux réciproques, convergence et résidus séparés. |

## TOPOLOGY — 1.7.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| L-01 | P0 | Graphe dynamique des contacts et liaisons, contraintes à ancrages physiques | Attaches, pivots, glissières et articulations ; réactions et énergie. |
| L-02 | P0 | Rupture, fragmentation et remeshing conservatifs | Fragments, déchets, moments et énergie de fracture ; aucune perte non déclarée. |
| L-03 | P1 | Découpe, perforation, abrasion et compression avec outil et travail | Volume réellement retiré, copeaux/poussière, effort et énergie consommés. |
| L-04 | P1 | Dégradation, renforcement, réparation et démontage financés | Stock débité, nouveaux paramètres mécaniques, rupture/réparation mesurables. |

## MECHANISMS — 1.8.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| N-01 | P0 | Contraintes de rotation, axes, pivots et transmission dynamique | Réactions, couple, vitesse et travail ; comparaison analytique. |
| N-02 | P1 | Leviers, roues et poulies comme assemblages de primitives | Rapports émergents de la géométrie, pas de recette de création. |
| N-03 | P1 | Engrènement, chaînes de transmission, jeu et pertes | Couples transmis, frottement, glissement, surcharge et rupture. |
| N-04 | P1 | Validation de mécanismes composés sous charge | Rendement, conservation et convergence sur références indépendantes. |

## ADAPTIVE — 1.9.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| A-01 | P0 | Îlots de contraintes et activation locale des régions sollicitées | Différentiel contre calcul intégral ; interactions aux frontières conservées. |
| A-02 | P0 | Sommeil/réveil de structures chargées avec borne d’erreur | Réveil sur charge, contact, changement thermique ou topologique ; pas de mouvement supprimé silencieusement. |
| A-03 | P1 | Résolution adaptative, coarsening conservatif et compilation incrémentale | Raffinement dynamique, erreurs et invariants mesurés ; invalidation correcte. |
| A-04 | P2 | Benchmarks CPU/RSS sur scènes denses et persistantes | Comparaison à précision égale, durée prolongée, percentiles, mémoire de pointe et profils mobiles. |

## PHYSICAL WORLD — 2.0.0

| ID | Priorité | Tâche restante | Critère de validation |
|---|---|---|---|
| W-01 | P0 | Unifier états, horloges, identités, inventaires et bilans énergétiques multiphysiques | Masse unique, échanges travail/chaleur, pertes et résidus distincts ; pas de double comptage. |
| W-02 | P0 | Contrat public versionné : preview/commit, refus structurés, transactions et persistance durable | Concurrence, révisions, idempotence, interruption/reprise et rejet des snapshots falsifiés ou incohérents dans le modèle de confiance. |
| W-03 | P0 | Scénario autonome complet excavation-eau-mélange-transport-liaison-empilement | Construction réellement séquentielle, aucune recette de mur ; masses et énergie vérifiables. |
| W-04 | P0 | Charger, perturber, renforcer puis démonter la même structure | Stabilité et effondrement observés selon paramètres, matériaux récupérés et déchets comptés. |
| W-05 | P0 | Audit indépendant, tests adversariaux, références et seuils d’erreur par solveur | Conservation, convergence, replay, refus, non-régression des ports historiques ; critères bloquants documentés. |
| W-06 | P1 | SDK et validation des consommateurs via contrats injectés | COUPLING orchestre, MORPHOS représente, ZETA apprend ; aucune dépendance directe dans HYDROS. Migration et compatibilité vérifiées par responsables. |
| W-07 | P1 | Livraisons stables intermédiaires et release 2.0.0 | Versionnement propre, CI, notes de migration, mesures et tag seulement après satisfaction des critères. |

## Travaux transversaux

- [ ] X-1 (P0) : Séparer données mesurées, estimées et conventions fictives ; définir unités SI et budgets normalisés sans conversion implicite.
- [ ] X-2 (P0) : Définir pour chaque opérateur limites numériques, contrats de refus, provenance, tolérances et témoins de conservation.
- [ ] X-3 (P0) : Tester contre solutions analytiques, références indépendantes, cas adversariaux et raffinement ; envisager certification formelle des invariants discrets sans prétendre certifier tous les solveurs.
- [ ] X-4 (P1) : Documenter les schémas publics, exemples headless et migration ; vérifier les versions des consommateurs avec leur responsable.
- [ ] X-5 (P2) : Automatiser rapports reproductibles, profils CPU/mémoire et suivi des régressions.

## Axe physiologique indépendant à préserver et poursuivre

- [ ] BIO-1 (P0) : RESILIENTIA : auditer et consolider transport régional, coûts de compensation, conservation et stabilité des cycles contractiles.
- [ ] BIO-2 (P0) : AETAS : dégradation et réparation locales financées, bilan matière-énergie et rétroactions circulation/intégrité.
- [ ] BIO-3 (P1) : OECONOMIA : ressources finies et prélèvements/consommation via les contrats physiques, sans duplication de stocks.
- [ ] BIO-4 (P1) : Régimes viables conditionnels sans échéance d’âge imposée ; séparation de la physique fictive et des affirmations biomédicales.
- [ ] BIO-5 (P0) : Tests de non-régression des ports physiologiques et contrats historiques à chaque livraison.

## Ordonnancement

CONTACT → MANIPULATION → TERRAIN et CONSTITUTIVE → HYDRAULICS et THERMOPHASE → TOPOLOGY → MECHANISMS → ADAPTIVE → PHYSICAL WORLD. Les premières liaisons et le banc d’essai intégré évoluent en parallèle ; la performance et les tests commencent dès CONTACT. Les tâches physiologiques sont un axe distinct, sans changement de leur feuille de route. Les jalons intermédiaires ne sont pas validés par un simple changement de numéro. Aucun délai calendaire n’est affirmé.

Total : 44 tâches de jalons, 5 transversales et 5 physiologiques. Publication directe sur main, incréments contrôlés et tests avant release stable. Aucun code ni version modifié par ce document.

## Consolidation increment
C-01: linear TOI query added (world integration, angular/accelerated CCD remain open). C-03/C-04: residual diagnostics and stack refinement fixture added; full coupled friction validation and collapse benchmarks remain open. C-02 remains open. See ORIENTED-WORLD.md.

C-02 increment: finite supporting-edge closest points and persistentWorldPort v2 with conservative matched warm starts; numerical feature continuity and independent edge validation remain open.

C-01 increment: event-driven continuousWorldPort for a bounded zero-gravity sphere/fixed-obstacle world. Angular cuboid and accelerated CCD, integration with persistent loaded contacts and certified degeneracy handling remain open.

C-01/C-02 integration increment: hybridWorldPort v3 shares the persistent solver and schedules linear TOI or motion-bounded substeps under gravity and rotation. Exact accelerated/rotational TOI, robust simultaneous impacts, independent numerical certification and scalability remain open.

C-05 increment: convexContactPort v1 supports closed homogeneous convex meshes, analytic tetrahedral mass properties and GJK/EPA pair queries. General world integration, convex manifolds, swept convex collisions and broader independent validation remain open.

## Interoperability requirements — representation consumers
See [PHYSICAL-OBSERVATION-v1.md](PHYSICAL-OBSERVATION-v1.md). Initial read/transaction observations and native directional circulation witnesses implemented. Map remaining requirements to existing MANIPULATION, TERRAIN, CONSTITUTIVE, TOPOLOGY, physiological and X-04/W-06 gates; no new game timeline or closure of open physics tasks.

C-05: convexHybridWorldPort v4 integrates homogeneous convex mesh bodies into common persistent/swept solver; independent validation and performance, general tilted manifolds and PHYSICAL WORLD material binding remain open.

Convex PHYSICAL WORLD v2 and observation v2 candidate: native mass/volume binding and revisioned convex pose observations; remeshing, consumer validation and full coupling remain open.

1.1.1 corrective distribution gate: 380 source tests passed; supported convex benchmark remains above real-time budget. No promotion of general dynamic solver to stable; C-01–C-05 residual validation gates remain open. See RELEASE-1.1.1.md.

M-01/M-02 increment: dynamicManipulationPort v1 / snapshot v5, reduced shared-point bilateral grip coupled to native contact iterations. No prescribed relocation; force/torque envelope, slip/loss, reaction telemetry. Dynamic jaw geometry, continuous actuator work, material transaction and consumer integration remain open.

M-01/M-02: dynamicPhysicalWorldPort v3 binds native actors to material-backed mobile bodies; no prescribed carry or arbitrary target impulse in v3. Grip observations and deltas exposed via physicalObservationPortV3. Continuous actuation, true articulated grippers, tool contacts and consumer validation remain open.

M-01–M-04 increment: actuatedManipulationPort v1 / snapshot v6 with sampled force/torque work ledger, multipoint grips, reduced hinge angular rows and native tool pushing. Continuous convergence, joint limits, material binding and calibrated tool geometry remain open.

M-01–M-04 integration: actuatedPhysicalWorldPort v4 / physicalObservationPortV4; native ledger mirror and grouped constraints, sampled wrench advance. General articulated locomotion, convergence, tool transformations and consumer validation remain open.

M-01–M-04 / L-01 increment: articulatedWorldPort v1 / snapshot v7, native ball/hinge/slider constraints and reciprocal motor ledgers. Drift, long-duration convergence, material binding, anatomical integration and general mechanisms remain open.

CINEMATICA increment: CIN-01/03/04 native mixed constraints and antagonistic effort, CIN-05 fixed contact impulse telemetry, CIN-06 geometric support indicator. Material binding, locomotion/recovery validation and stable gate remain open.

CIN-02/07: native material ledger binding and versioned joint observations via cinematicaPhysicalWorldPort and physicalObservationPortV5, opt-in. Anatomical ownership and consumer validation remain open.

CIN-05/06/08 validation extension: ground-friction differential, passive perturbation damping and repeated antagonist cycles. Full gait, active recovery controller, load endurance and consumer integration remain gates before MANIPULATION stable.

CIN-06 reduced active feedback: bounded PD effort from observed hinge/slider state, funded via antagonist command; supported hinge recovery test. Whole-body balance, fall recovery and learned gait remain open.

CIN-04/07: v5 explicit actorSegments ownership, two independent segment grips on one material body, aggregate actor limits and replay validation. No anatomy or automatic limb identification.


## MORPHOS FORM II — exigences complémentaires
Voir [FORM-II-INTEROPERABILITY.md](FORM-II-INTEROPERABILITY.md) pour les critères supplémentaires associés à T-03, K-01–K-04, L-02–L-04, M-04, X-2/X-4 et W-02/W-06. Aucun nouveau solveur ni contrat opérationnel revendiqué. LOCOMOTIO reste le prochain sous-lot de MANIPULATION ; jalons inchangés.


LOCOMOTIO: first LOC-01/02/03/07 increment, native five-body bilateral fixture, alternating load and periodic funded feedback. LOC-04 frictionless negative control; net directed stride not validated. LOC-05/06 and prolonged LOC-08 remain open. See [LOCOMOTIO-v1.md](LOCOMOTIO-v1.md).

LOC-02/04: eventLocomotioPort v2, native feedback phases with two-sample witnesses and timeout; directional progression fixture and frictionless negative control. No periodic stability, general terrain or full recovery claim. See LOCOMOTIO-II-v2.md.

LOC-04/08 validation: 4 and 8 alternating steps in the baseline fixture; 2 ms refinement stalls after 3 steps. No convergence or stable gait claim. [Measured results and reproducibility](LOCOMOTIO-II-VALIDATION.md).

STA-01/04: STABILITAS v3 hysteresis and bounded double-support recovery. STA-02/03 direction observation/guard only, no lateral/yaw control. STA-05/07 refined fixture; STA-08 batch feedback. STA-06 terrain still open. See STABILITAS-v3.md.

STA-06 terrain sensor candidate: native finite box top-face height/slope, clearance and endpoint envelope; no gait adaptation yet. STA-08 benchmark for batch feedback and independent mechanics sampling. See TERRAIN-SUPPORT-v1.md.

STA-02/03 increment: optional observed-state differential stride controller and eight-step controlled comparison; general active steering and anatomy remain open.

STA-06: opt-in single finite longitudinal ramp in STABILITAS; native slope-frame clearance and four-step uphill fixture. General slope adaptation, changing supports and obstacle traversal remain open.

STA-01–08 measured validation and residual gates: [STABILITAS-VALIDATION.md](STABILITAS-VALIDATION.md). No stable promotion or full endurance/convergence claim.

EFF-01/03 initial increment: transaction-local native primitive frame cache, stage profiling and differential benchmark. See EFFICIENTIA-v1.md.

EFF-04/05/07: native constraint islands plus exact intra-sample fixed-point skipping (no persistent sleep); shared-floor multi-organism differential fixture and loaded-sphere benchmark. Persistent topology and approximation gates remain open.

EFF-02/06: reusable topology index handle, validated against native topology on every step; optional bounded step-doubling endpoint estimator with explicit tolerances and atomic rejection. Full chain compilation, rigorous error bounds and adaptive speedup remain open.

EFF-07/08: opt-in native optimization flags wired to STABILITAS; complete-gait differential benchmark and browser/mobile measurement harness. Actual mobile results remain pending.

EFF-01–08 measured results and residual gates: [EFFICIENTIA-VALIDATION.md](EFFICIENTIA-VALIDATION.md). Whole gait final-state equality, 1.78x measured elapsed gain; still 9.42x slower than real time. No stable promotion.

CMP-01/02/03/05/07 initial increment: compact scratch, directional rows and masses, experimental f64 dot kernel. Full block compilation remains open; see COMPILATOR-v1.md.

CMP-04/06: optional bounded joint warm guesses within public step, energy nonincrease admission; residual-based island stopping with explicit dimensional tolerances. General persistent warm cache and rigorous bounds remain open.

CMP-08: population scaling and whole-gait differential benchmark; bounded eight-chain fixture, independent funding; exact and approximate modes separated.

CMP-01–08 measured results: [COMPILATOR-VALIDATION.md](COMPILATOR-VALIDATION.md). Exact arithmetic mode equivalence on measured fixtures; 1.61x whole-gait gain; active-chain warm/residual optimization negative result. No stable promotion.

NUC-01–04 initial candidate: private packed body/constraint state and 3x3 response blocks, optional projected block solve; native guards preserved. WASM/SIMD and population benchmarks pending. See NUCLEUS-v1.md.

NUC-05/06: optional complete packed directional iteration in scalar and SIMD WebAssembly, reproducible C source/build and dedicated native validation workflow. NUC-08 population and gait benchmarks.

NUC-07: optional Node worker pool on actual packed connected components, reciprocal native output and bounded synchronization; differential test and benchmark. Browser worker orchestration remains open.

NUC-01–08: [measured validation and remaining gates](NUCLEUS-VALIDATION.md). Serial WASM/SIMD benchmark and native 445 tests passed. 3.01x whole-gait gain vs COMPILATOR; still 3.20x slower than real time. No stable promotion.

ACC-01/02/04/05 initial increment: native stage profile, private axes reuse, scratch retention and direct WASM memory, redundant drift calculation removed. See ACCELERATOR-v1.md.

ACC-03: compiled swept/current broad-phase AABB scan, native narrow phase retained; differential WASM test.

ACC-04: optional batched translation/quaternion multiplication in WASM with native normalization and angular guard; native reference retained.

ACC-06: point grip/angular pivot packed iteration and native reaction/energy witness checks; legacy binaries/parallel fallback for coupled grip substeps.

ACC-07: Node shared-buffer indexed JS workers; WASM shared linear memory and browser asynchronous orchestration remain open.

ACC-08: reproducible same-run profile and real-time qualification benchmark; admission caps unchanged.

ACC-01–08 measured qualification: [ACCELERATOR-VALIDATION.md](ACCELERATOR-VALIDATION.md). Same-run SIMD gait 1.760x speedup, still 1.8385x slower than real time; shared JS workers remove copies but not latency. Limits retained, no stable promotion.

CON-01–03: compiled primitive cuboid SAT projections, clipping and correction, native convex/edge/CCD paths retained. See CONTINUUM-v1.md.

CON-04–06: private primitive cache across calls with exact per-coefficient invalidation, direct native validators replace discarded observations; convex and full transaction optimization remain open.

CON-07: experimental Node shared WASM memory, indexed row solve and differential regression; browser orchestration open.

CON-08: dedicated same-run population, shared SIMD and prolonged gait qualification; real-time gate remains measurement-based.

CON-01–08: [measured qualification](CONTINUUM-VALIDATION.md), 1.178x four-step gain, shared SIMD validated, real-time unmet; both modes refuse after 14 of 16 target steps on native joint axis drift. No stable promotion or capacity increase.

EQU-01–04: experimental error-target stabilization and owner-ledger funding; native guard details. See EQUILIBRIUM-v1.md.

EQU-05–07: closed loop test, batched independent box SAT and observation validation deduplication. No global convergence claim.

EQU-08: 16/64/256-step targets, original and explicitly extended fixture, guard refusals and separate correction ledger reported. Qualification measured, not presumed.

EQU-08 follow-up: preserve swept minimum by conservative tail partition, explicit refusal time diagnostics; physical relaxation time option and refinement regression. Repeat 256 target before qualification.

EQU-01–08: [measured qualification](EQUILIBRIUM-VALIDATION.md). Historical axis refusal identified at leg1; funded correction completes 16 and 64 steps, initial extended target stops at 235/256 on swept resolution. Conservative tail follow-up separately qualified. No real-time or stable promotion.

EQU-08 follow-up confirmed: 454 native and 10 WASM tests pass; 247/256 achieved, one conservative tail repartition; final direction-envelope refusal at 0.250456211 m lateral offset against 0.25 m limit. Correct steering, retain guards; no real-time/stable promotion.

PER-01–04: optional continuous stride and support feedback, predicted envelope recovery, native witnesses and hard caps retained. See PERPETUITAS-v1.md.

PER-06: exact per-solve kinetic memoization in serial packed stabilization, native work witnesses unchanged.

PER-07/08: dedicated endurance target jobs and synchronized isolated ensemble, native shared-world population control remains open. Targets are not achievements until measured.

PER-01–08: [measured qualification](PERPETUITAS-VALIDATION.md). 459 native + 11 WASM tests pass; 16-step refined/perturbed and isolated two-member tests pass. Long continuous time-law targets refuse at 23 steps; ablations 91/100/102, historical 247 remains best. No default or stable promotion. Shared-world endurance, recovery robustness and real-time open.
