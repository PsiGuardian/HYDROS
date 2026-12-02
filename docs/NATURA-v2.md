# NATURA v2 — Contrat de survie écologique localisée

Livraison W14-C.1.1 ; profil de simulation ZETA 1.9.3 (`natura-v2`). Remplace NATURA v1 pour les nouvelles parties. Les ports restent versionnés indépendamment de la livraison. Le terrain est fini (126 × 115 m), avec les mêmes 12 × 12 cellules pour humains et animaux. Le code de ZETA ne connaît ni Three.js, ni ARKHÉ, ni HYDROS : le port physique est injecté par COUPLING. HYDROS et MORPHOS n'importent aucun autre framework.

## Port `wildlife` v1 (HYDROS)
- `prepare(cells, config)` : initialise les sites aquatiques du scénario avant création des stocks ; aucun apport arbitraire ultérieur. `sites(field, config, medium)` : observations de sources localisées. Les deux habitats terrestres/aériens partagent les mêmes sites terrestres ; les poissons ont six sites aquatiques sur la carte actuelle.
- `founder`, `contains`, `cellAt`, `center`, `distance`, `spatialDistance`, `move` : positions admises, pas bornés, aucun déplacement logique par le renderer. Terre : navigation A* statique ; eau : courbe de la rivière et profondeur admissible ; air : ascension, déplacement et atterrissage, avec hauteur et obstacles échantillonnés. Le vol et la nage sont cinématiques, non des solutions aérodynamiques/hydrodynamiques.
- `access` : site, cellule, portée horizontale 0,9 m, chemin physique, atterrissage pour un oiseau. `grounded` : contact au sol conventionnel pour l'air. L'observation et la mémoire des sites appartiennent à ZETA.
- `shelters`, `shelterAccess`, `shelterProtection` : lieux d'ombre près des arbres et coefficient de conductance 0,85 seulement lorsque l'accès est vérifié. Ce n'est pas un modèle météorologique ou un abri fabriqué.

## Port `portableFood` v1 (HYDROS)
- `initialize(field)`, `carried(field, id)`, `collect(field, grid, id, position, site, requestedG)`, `eat(field,id,requestedG)`, `abandon(field,grid,id,position)`, `assert(field,grid,liveIds)`.
- Tous les transferts portent sur des grammes entiers non négatifs. Collecte limitée à 300 g par porteur ; le prélèvement doit être local, et débite la source une seule fois. La consommation ultérieure débite la réserve portable, non le stock environnemental. Une réserve accompagne l'identité du porteur. À sa mort, le reliquat est enregistré à sa position ; le ramassage des réserves abandonnées n'est pas encore implémenté.
- Invariant : collecte cumulée = ingestion depuis la réserve + masses actuellement portées + masses abandonnées. Le port s'appuie sur le registre de stocks METABOLISMOS, sans nouvelle source de matière.

## Port `edibleTissue` v1 (HYDROS)
- `initialize(field,founders)`, `birth(field,id,species)`, `feedPlant`, `death`, `sites`, `preyReach`, `access`, `eat`, `assert`. Registre d'une fraction comestible abstraite, en grammes entiers ; pas de bilan du corps entier. Masse initiale du scénario : mammouth 15 000 g, oiseau 300 g, poisson 150 g, loup 2 000 g. Nouveau-nés : fraction initiale 0 g. 20 % arrondis par défaut de la nourriture ingérée sont retenus dans le registre ; valeurs provisoires.
- À la mort, transfert unique de la fraction vivante à une carcasse localisée. Les loups peuvent sélectionner une carcasse ou poursuivre un oiseau au sol ; une prédation est revalidée à la portée physique avant exécution. Le prélèvement de chair réduit une carcasse finie, sans nouveau débit végétal. Aucun bénéfice énergétique sans reçu positif.
- Invariant du sous-registre : masse fondatrice + assimilation végétale = fraction vivante + fraction des carcasses + masse métabolisée de chair. Le registre de prélèvements végétaux et celui de biomasse ne doivent pas être additionnés comme deux sources indépendantes.
- Les carnivores ne prélèvent pas le stock végétal. Aucun recyclage, décomposition, biomasse maternelle, respiration aquatique chimique ou corps complet n'est certifié.

## MORPHOS `animalPose` v1
Fonction pure, entrée espèce, déplacement, distance visuelle, temps visuel, action, vol. Retour angles de membres et appendices, sans mutation du monde ni dépendance Three.js. Les GLB historiques sont instanciés par le client ARKHÉ ; positions et stocks proviennent de la projection. MORPHOS ne décide pas de la survie. Les oiseaux au sol ne battent plus des ailes dans le profil localisé.

## Projection et persistance
La vue SDK expose `fauna.version=2`, positions natives, sites aquatiques, carcasses accessibles à la faune et reçus physiques. COUPLING projette et vérifie les versions, sans autorité concurrente. ARKHÉ affiche les ressources et les marqueurs de carcasse, jauges et réserve portée. Les marqueurs sont indicatifs, pas une géométrie anatomique de carcasse. Les profils antérieurs à NATURA restent disponibles quand ils sont compatibles ; NATURA v1 n'est pas migré automatiquement. Créer une partie nouvelle.

Ce document est un contrat d’interface distribué ; les implémentations des autres moteurs ne sont pas embarquées.
