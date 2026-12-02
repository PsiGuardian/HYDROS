# HYDROS — Exigences de transformation géométrique FORM II

Source : [MORPHOS D2 — FORM II, HYDROS #3](https://github.com/PsiGuardian/HYDROS/issues/3#issuecomment-7339940432).
Statut : exigences d'interopérabilité reçues, non implémentées par ce document.
Les candidats géométriques de MORPHOS ne sont pas des réalisations physiques ni des transactions HYDROS.

## Autorité et état actuel
TRANSFORMATION v1 conserve son contrat historique : partition orthogonale idéale d'un cuboïde sans trait de coupe, comptabilité de matière et coût déclaré, regroupement non lié mécaniquement. PHYSICAL WORLD v5 conserve le refus des modifications de masse des corps liés tant qu'un remaillage conservatif n'est pas disponible. Aucun nouveau numéro de port ou de distribution n'est attribué ici.

## Critères d'acceptation ajoutés aux tâches existantes

| Tâches | Exigence FORM II |
|---|---|
| T-03 / L-02 | Partition et fragmentation convexes ; identité des fragments, correspondance parent-enfants, remaillage conservatif et inerties résultantes. |
| M-04 / L-03 | Découpe oblique, perforation et abrasion admises par contact/outil, résistance et travail ; distinguer partition idéale, trait de coupe et débris réellement modélisés. |
| K-01 / K-03 / K-04 | Déformation, compression et cisaillement selon loi déclarée ; ne pas assimiler conservation géométrique du volume et conservation de masse ; suivre densité, composition et phase séparément. |
| K-02 / K-03 / L-04 | Mélange, stratification et recouvrement par transfert effectif de constituants, géométrie résultante, propriétés et attaches ; aucune matière créée par une couche graphique. |
| X-2 / X-4 / W-02 / W-06 | Contrat public versionné de géométrie avant/après, unités SI, repères, orientation, topologie, tolérances, identifiants persistants de pièces et attaches, témoins de conservation et refus atomiques. |

## Témoins à prévoir
Le futur reçu natif distingue :
- identifiant d'opération et révisions, entrées consommées/transformées, pièces conservées, sorties nouvelles et débris ; filiation et devenir des attaches explicités ;
- géométries natives avant/après avec repère local, position, quaternion, topologie et tolérances ; centre de masse, volume et inertie si déterminés par le modèle ;
- masses par constituant et phase avec unités, densités et provenance, résidu et règle de quantification ; fractions massiques distinctes des fractions volumiques ;
- travail débité, énergie mécanique, chaleur, énergie de rupture, export et résidus seulement lorsqu'ils sont modélisés ; coût déclaré distingué d'un bilan physique vérifié ;
- provenance du solveur et domaine d'admission, statut explicite des grandeurs non simulées.

Ce sont des exigences, pas un schéma public opérationnel. Les valeurs non déterminées restent indisponibles. Un reçu historique ne prouve pas une possession actuelle. Une proposition géométrique MORPHOS n'est pas une confirmation ; COUPLING ne doit valider que les transactions natives admises et commises par HYDROS.

## Ordonnancement
LOCOMOTIO reste le prochain sous-lot de MANIPULATION. Le présent complément est rattaché à TERRAIN, CONSTITUTIVE, TOPOLOGY et aux gates transversaux existants ; aucune renumérotation. Préserver les ports historiques, l'axe physiologique et l'indépendance des frameworks. Toute promotion exige tests natifs, bilan, convergence et validation des consommateurs dans le périmètre revendiqué.
