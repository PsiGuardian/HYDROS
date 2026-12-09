## 1.5.16 — GENERALIZATIO III · DYNAMICA (candidat autonome)

Voir [docs/DYNAMICA-v1.md](docs/DYNAMICA-v1.md) : contrats, qualifications et limites. Pas de promotion stable ni d'admission physique d'Origins.

## 1.5.15 — GENERALIZATIO II · COMPOSITIO (candidat autonome)

Voir [docs/FACET-CCD-v1.md](docs/FACET-CCD-v1.md) pour les nouvelles capacités, invariants, qualifications et limites. Pas de promotion stable ni d'admission physique d'Origins.

## 1.5.14 — GENERALIZATIO I · FACET SUPPORT (standalone candidate)

Read-only oriented multifacet support probes and contact frames; unknown materials remain unknown. 11 targeted tests passed. No dynamic contact or locomotion admission. See [docs/FACET-SUPPORT-v1.md](docs/FACET-SUPPORT-v1.md).

# HYDROS 1.5.0 — ONTOGENESIS / TRANSFIGURATIO

Current main development version, experimental candidate. CONTACT 1.1.1 remains the previous stable release scope; PHYSICAL WORLD v5, locomotion, lifecycle and metabolic networks are not yet qualified as a stable release. See [1.5.0 scope](docs/RELEASE-1.5.0.md). Run `npm test` and `npm run version:check`. External workspace version pins must be synchronized by integration maintainers; no automatic stable dependency upgrade.

## 1.0.12 — ANATOMIA : port v2 de transport conservatif avec identité des régions, API v1 maintenue.

## W15-B.1 — CAUSA (candidat partiel)
ZETA 1.12.0, HYDROS 1.0.9, COUPLING 0.2.23, ARKHÉ 0.0.32 ; MORPHOS 1.1.4 inchangé. ECHO v3 : repères statiques physiquement observés, navigation d'enquête et fréquence conditionnelle à deux sites. Aucune source Ψ révélée. 953 tests distincts sans échec, suites restantes relancées après limite d'exécution ; six pilotes libres sans contre-épreuve spatiale observée. Pas de causalité démontrée ni de recette WebGL. Nouvelle partie ; echo-v2 non migré. Conserver les 226 obligations R6. Voir `docs/architecture/W15-B.1-CAUSA.md`, `Coupling/contracts/echo-v3.md`, `docs/reports/W15-B.1/VALIDATION.md`.

## 1.0.7 — CONFLUENTIA
Export géométrique autonome `radialBand` : anneau orienté, distance, atténuation linéaire conventionnelle. Voir `docs/RADIAL-FRONT.md`. Aucune règle cognitive ou de gameplay.

## 1.0.6 — KINESIS
Port kinesisPort v1 : admission statique du volume des gestes et trajet à reculons limité. Voir `docs/KINESIS.md`.

## 1.0.5 — NATURA
Exports publics `wildlifePort`, `portableFoodPort`, `edibleTissuePort` : trajectoires terre/eau/air, accès local, ombre, conservation de nourriture portable, fraction animale comestible. Aucune décision biologique ou dépendance ZETA/MORPHOS/ARKHÉ. `npm test` inclut les tests autonomes. Voir `docs/NATURA-v2.md`.

# HYDROS Physics Framework / BIOSPHERA

**W13-VITA-C.2 — BIOSPHERA (noyau v1).** Profil actuel des nouvelles parties : ressources environnementales partagées entre humains et animaux dans HYDROS, sans stocks parallèles de FAUNA. Les profils historiques restent identifiés distinctement. Voir `docs/architecture/W13-VITA-C.2-BIOSPHERA.md` et `Coupling/contracts/biosphere-v1.md` à la racine. Versions de livraison déclarées dans `workspace.json` ; `node tools/versions.mjs --check` refuse les mélanges.

**W13-VITA-C.1 — METABOLISMOS (port v1).** Nouvelles parties : `metabolism: "metabolismos-v1"` avec VITA, PHYSIOLOGIA et FAUNA. Réserves environnementales finies (g), prélèvements, charge thermique (J), contrat HYDROS injecté. Les profils historiques restent disponibles. Bilan corporel fermé, ressources communes à la faune, climat, vêtements physiques et recette navigateur restent ouverts. Voir `docs/architecture/W13-VITA-C.1-METABOLISMOS.md` et `Coupling/contracts/metabolism-v1.md` à la racine.

Framework physique autonome, ES Modules, Node.js ≥20 et navigateurs modernes, sans dépendance npm externe. HYDROS est l'autorité physique ; ZETA décide, MORPHOS représente la forme, ARKHÉ ou un autre hôte orchestre et affiche.

```bash
npm test
npm run benchmark:structure
npm run benchmark:acceleration
npm run benchmark:causality
npm run benchmark:analytic
npm run benchmark:multiscale
npm run benchmark:compiler
npm run benchmark:transformation
npm run benchmark:multiphysics
npm run benchmark:validation
npm run benchmark:materials
npm run benchmark:thermos
npm run benchmark:fluids
npm run benchmark
npm run serve
```

Laboratoires : `http://127.0.0.1:8080/lab/structure.html`, `http://127.0.0.1:8080/lab/materials.html`, `http://127.0.0.1:8080/lab/thermos.html`, `http://127.0.0.1:8080/lab/fluids.html` et `http://127.0.0.1:8080/lab/mechanics.html`. Le serveur Python est destiné à un usage local de développement.

| Port v1 | Fonction | Documentation |
|---|---|---|
| MATTER | Propriétés de quatre matériaux de référence, spécimens, stocks et sondes | API historique ci-dessous |
| MECHANICS | Réseaux axiaux linéaires, masses nodales, forces, énergie | [MECHANICS.md](docs/MECHANICS.md) |
| FLUIDS | Navier–Stokes incompressible 2D périodique, MAC, FFT, RK3, vorticité | [FLUIDS.md](docs/FLUIDS.md) |
| THERMOS | Conduction hétérogène, convection, sources et flux, transferts de dissipation | [THERMOS.md](docs/THERMOS.md) |
| MATERIALS | Registre ouvert, composites, propriétés et plans de masse | [MATERIALS.md](docs/MATERIALS.md) |
| STRUCTURE | Réseaux géométriquement non linéaires, flexion discrète, contacts et rupture | [STRUCTURE.md](docs/STRUCTURE.md) |

```js
import {HydrosFluids,taylorGreen} from './index.js';
const {u,v}=taylorGreen(32,{viscosity:.01});
const flow=new HydrosFluids({nx:32,u,v,viscosity:.01});
flow.step(.1);
console.log(flow.report());
const sample=flow.sampleMatter(3,4,293.15); // temperature supplied by host
```

### MATTER (historical API unchanged)

```js
import {HydrosMatter, HYDROS_PORT_VERSION} from './index.js';
const physics = new HydrosMatter([{materials: 3}]);
const design = {a:0,b:1,fraction:50,porosity:.2,aspect:1,orientation:'parallel'};
const result = physics.experiment(0, design);
console.log(result, physics.report());
const restored = HydrosMatter.restore([{materials:3}], physics.snapshot());
```

Indices 0 pierre, 1 bois, 2 fibres, 3 argile ; bits terrain 0,1,2,4. `DESIGN_SPACE`, `SOLIDS`, `normalizeDesign`, `designId`, `designInputs`, `evaluateDesign`, `probeFluid` sont non consommants. `availableMaterials`, `cellReport`, `report`, `experiment`, `setFluid`, `snapshot`, `restore`, `assert` conservent leurs contrats. 120 g et 60 J par expérience réussie. `setFluid` attend une viscosité dynamique (Pa·s), contrairement à FLUIDS qui attend ν (m²/s). `sampleMatter` effectue cette conversion et exige la température. Aucune rétroaction physique automatique de la sonde.

### Limites

FLUIDS est 2D, densité constante, domaine périodique, sans obstacle ni surface libre. La projection FFT impose les tailles de grille puissances de deux (8–128). Pas de solveur de turbulence ni de couplage fluide-solide. THERMOS est 2D, conduction à coefficients constants dans le temps, advection amont périodique à capacité volumique uniforme, couplage thermique unidirectionnel par transactions explicites. Le résidu numérique ne devient jamais automatiquement de la chaleur. Pas de rayonnement, de chaleur latente ni de rétroaction thermique. MATTER et MECHANICS restent leurs modèles idéalisés d'origine. Les résultats numériques ne sont pas une certification Lean. [Contrats de couplage](docs/COUPLING.md) · [Roadmap](ROADMAP.md).

### THERMOS

```js
import {HydrosThermos} from './index.js';
const heat = new HydrosThermos({nx:32, density:1000, heatCapacity:4180,
  conductivity:.6, temperature:293.15, boundaryFlux:[100,0,0,0]});
heat.step(.1);
console.log(heat.report());
```

61 tests réussis (22 nouveaux) et benchmark reproductible : `results/thermos/`. Les anciens fichiers physiques sont identiques à 0.3.0 ; seul le numéro de version attendu dans le test MATTER a changé. Voir [THERMOS.md](docs/THERMOS.md).

### MATERIALS

Registre vide par défaut, matières arbitraires identifiées par ID et révision immuable. Propriétés inconnues explicites, déclarations de provenance et intervalles indicatifs. Composites idéaux à fractions massiques entières (ppm), conductivité et rigidité axiale selon les directions principales, plans massiques exacts en grammes (BigInt). Aucune création de stock et aucune fabrication automatique. Voir [MATERIALS.md](docs/MATERIALS.md) et le laboratoire. 78 tests réussis, dont 17 nouveaux ; les douze fichiers historiques de calcul, couplage et protocole/Worker sont inchangés. Les tests historiques n'ont changé que pour le numéro de version attendu. Les résultats des 99 mélanges synthétiques sont dans `results/materials/`.


### STRUCTURE

Nouveau solveur indépendant du MECHANICS linéaire : positions 3D actuelles, forces axiales orientées, charnières de flexion à référence droite, contacts sphère–sphère explicites et plans fixes à pénalité sans frottement, rupture fragile irréversible en traction/compression. Bilan séparé des énergies axiale, de flexion et de contact, travail, amortissement, perte à la rupture et résidu numérique. Les masses nodales restent inchangées après rupture ; aucune fabrication ni transfert de stock. `materialStructureBar` permet de préparer des coefficients nominaux avec hypothèse de rupture explicite et refus des données inconnues. Port v1, Worker, snapshots et laboratoire autonome. Limites : 512 nœuds, 2048 barres/charnières chacune, 8192 paires de contact explicites ; aucun solveur de continuum, plasticité, frottement, contact de maillage ou localisation exacte de rupture.

```js
import {HydrosStructure} from './index.js';
const world=new HydrosStructure({
 nodes:[{position:[0,0,0],mass:1,fixed:true},
        {position:[1,0,0],mass:1,displacement:[0,.2,0]}],
 bars:[{a:0,b:1,young:100,area:1,tensileLimit:10}]
});
console.log(world.step(.1));
```

99 tests réussis, dont 21 nouveaux ; les 14 fichiers historiques de calcul, couplage et protocole/Worker restent inchangés. Validation numérique et limites : [STRUCTURE.md](docs/STRUCTURE.md), `results/structure/`. Les cinq configurations du laboratoire sont testées sous Node et le Worker est testé inter-thread ; Chromium bloque la navigation locale dans l'environnement de validation. Aucune certification Lean, aucun test mobile.

### ACCELERATION (0.6.1)

Exact discrete fixed-point shortcut, private reuse of force evaluations, deferred full reports via `advance`, and optional independent-state sharing via `StructureEnsemble`. 105 tests passed. No change of physical laws or snapshot schema. A 1497.67x speedup is measured for one exactly stationary 512-node chain (one 4 s call); the moving 512-node chain improves 1.85x with unchanged report workload. The 1024 identical independent moving copies share one state (484.96x computation only; 26.76x including all full reports). See [ACCELERATION.md](docs/ACCELERATION.md) and `results/acceleration/benchmark.json` for scope, reproducibility, and proposed causal factorization. The reference solver is retained for differential tests only. No universal thousandfold acceleration is claimed.

### CAUSALITY (0.6.2)

Exact ordered dependency cache for STRUCTURE v1, local force/stiffness records, signed-zero-aware zero-drift shortcuts and dense full-solver fallback. New detached `causalReport()` command and [laboratory](lab/causality.html), same physical snapshots. 116 tests passed; the 512-node independent-islands benchmark reuses 96.94% of interaction evaluations and improves final-report runtime 6.18x compared with 0.6.1, while the dense case is approximately unchanged. See [CAUSALITY.md](docs/CAUSALITY.md).

### ANALYTIC (0.6.3)

Optional direct continuous-time ballistic and axis-aligned fixed-anchor oscillator propagation, with whole-orbit conservative fracture/collapse admission, explicit numeric fallback, and immutable random-access compiled trajectories. Not bitwise Verlet replay. `inspectAnalytic`, `advanceAnalytic`, `compileAnalytic`, stateless ANALYTIC v1 and its Worker. 135 tests, laboratory at `http://127.0.0.1:8080/lab/analytic.html`. On the 512-node independent oscillator bank, full committed state at 4 s is 23.32x faster; 100 selected-node samples are 138.86x faster including compilation against full-world stepping, 31.29x against isolated numerical oscillator. See [ANALYTIC.md](docs/ANALYTIC.md) and raw results for errors and timing scope.

## MULTISCALE v1 (0.6.4)

Independent mechanical islands, separate local numerical clocks and guarded analytic trajectories before possible contact. Opt-in `inspectMultiscale` / `advanceMultiscale`, with `global`, `numeric`, `hybrid` policies and an atomic synchronization barrier. See [MULTISCALE.md](docs/MULTISCALE.md). Laboratory: `http://127.0.0.1:8080/lab/multiscale.html`. Historical STRUCTURE remains unchanged. Local timesteps and continuous propagation do not reproduce the global discrete trajectory bitwise. No additional npm dependency.

### COMPILER 0.6.5

Persistent mechanical plans, exact invariant states, analytic origins, guarded ballistic prefixes, local numeric fallback and identical-state sharing. `new HydrosCompiler(snapshot)`; `advance(seconds)` then `sample(node)`; `report()` and `snapshot()` materialize the world explicitly. `checkpoint()` and `HydrosCompiler.restore()` replay successful commands. See [COMPILER.md](docs/COMPILER.md). Laboratory: `http://127.0.0.1:8080/lab/compiler.html`. Benchmark results: `results/compiler/benchmark.json`. No external dependencies.

## TRANSFORMATION 0.7.0

Registre d'inventaire fermé, transactions atomiques et idempotentes, provenance par journal, conservation entière des masses par référence et des budgets de travail. Opérations génériques : fractionnement de stock, coupe idéale de parallélépipèdes sans trait de scie, regroupement sans liaison, séparation et transfert. Propriétés et capacités explicites ; aucun catalogue de recettes. Voir [TRANSFORMATION](docs/TRANSFORMATION.md), [couplage](docs/COUPLING.md), et `http://127.0.0.1:8080/lab/transformation.html`. Les coûts synthétiques ne sont pas un modèle de fracture ; les transactions ne créent pas de nouvelles substances ni de géométrie arbitraire. Pas de base de données durable ni de couplage automatique aux autres solveurs. Résultats : `results/transformation/` (195 tests au total). 

## MULTIPHYSICS 0.8.0

Optional reduced reciprocal coupling of FLUIDS, THERMOS and STRUCTURE. Mean-mode planar drag conserves pair momentum and recovers relative kinetic energy as heat; local finite-capacity solid/fluid heat exchange; declared temperature-dependent viscosity. Separate thermoelastic constitutive cell with adiabatic strain and heat steps. See [MULTIPHYSICS](docs/MULTIPHYSICS.md). No resolved immersed surfaces or automatic topology/inventory changes. Run `npm run benchmark:multiphysics` and open `/lab/multiphysics.html` after `npm run serve`.

## VALIDATION 0.9.0

Audit indépendant sur les états bruts (`auditMatter`, `auditMechanics`, `auditInventory`, `auditMultiphysics`, `auditClosedInterval`). Les seuils absolus d'énergie et de quantité de mouvement sont explicites, et non des garanties universelles. Correction des tolérances de synchronisation des deux ports thermiques ; suppression de rapports redondants dans MULTIPHYSICS. Le propagateur opt-in `compileUniformDrag` traite directement la solution continue d'un nœud libre et d'un fluide uniforme, sans échange thermique local ni forces extérieures. Il ne génère pas de snapshot Verlet.

Laboratoire : `http://127.0.0.1:8080/lab/validation.html`.

Voir [VALIDATION.md](docs/VALIDATION.md), les journaux et mesures dans `results/validation/`. Pour comparer à l'archive précédente extraite à côté de celle-ci : `npm run benchmark:compatibility -- ../HYDROS-Physics-Framework-0.8.0`. Les mesures de performance n'établissent aucun gain universel.

## INTEGRATION 1.0.0

Le SDK `HydrosClient` et le coordinateur `HydrosSession` offrent neuf ports persistants, des fonctions d'évaluation sans mutation, des lots atomiques locaux, des reçus idempotents et un checkpoint opaque rejouable. Les solveurs directs restent disponibles sans passer par le coordinateur. Le registre de capacités décrit les commandes, les unités et les limites effectivement prises en charge. La restauration ne prouve pas l'authenticité d'une sauvegarde ; la persistance durable, l'authentification et le raccordement des domaines restent à la charge de l'hôte.

```bash
sha256sum -c SHA256SUMS
npm test
npm run benchmark:integration
# Comparaison historique si la version précédente est extraite à côté :
npm run benchmark:integration -- ../HYDROS-Physics-Framework-0.9.0
python3 examples/integration-python.py
node examples/integration-host.js
npm run serve
```

Laboratoire : `http://127.0.0.1:8080/lab/integration.html`. Aucun nouveau paquet npm. Le serveur HTTP Python et le transport JSONL sont des outils locaux, pas des services de production. Voir [INTEGRATION.md](docs/INTEGRATION.md), [COUPLING.md](docs/COUPLING.md) et `results/integration/`. Les 262 tests réussissent (238 historiques, 24 nouveaux), et le banc réalise 153 comparaisons exactes avec les ports 0.9.0. Le surcoût transactionnel est mesuré séparément ; les lots et les forks locaux évitent le rejeu systématique des deux historiques les plus coûteux. L'intégration effective de ZETA, MORPHOS et ARKHÉ n'est pas livrée ici.


## 1.0.8 — RADIAL-FRONT v2
Géométrie autonome de contact balayé et traversée de rectangle XZ. Voir `docs/RADIAL-FRONT-v2.md`. Aucun couplage à un jeu.


## 1.5.17 — GENERALIZATIO IV · POTENTIA (candidat autonome)

Voir [docs/POTENTIA-v1.md](docs/POTENTIA-v1.md) : projection locale des commandes, impact normal redondant, contrats et refus. RSL-04/05 reste ouvert ; aucune admission territoriale ni promotion stable.

### ANTICIPATIO (1.5.18 candidate)

Conditional exact prediction and separation deadlines; see [ANTICIPATIO v1](docs/ANTICIPATIO-v1.md). No inferred physical bounds.

### THERMOMECHANICA (1.5.19 candidate)

See [THERMOMECHANICA v1](docs/THERMOMECHANICA-v1.md) for conditional thermal material and axial assembly queries. Not a calibrated dynamic assembly solver.
