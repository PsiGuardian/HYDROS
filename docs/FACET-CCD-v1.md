# FACET CCD v1 — candidat GENERALIZATIO II

`contact.linearSphereTriangleTimeOfImpact({originM,velocityMps,radiusM,durationS,triangleM})` retourne le premier instant candidat de contact d'une sphère en translation rectiligne avec un triangle statique fermé, des deux côtés. Les fenêtres de face, d'arête finie et de sommet réutilisent la racine d'entrée du CCD linéaire historique, factorisée dans linear-distance.js. Contact initial et tangence inclus. Les entrées hors limites et triangles dégénérés/mal conditionnés sont refusés.

`support.sweepFacetSupportSphere(handle, query)` réutilise les facettes du port statique et retourne tous les impacts co-premiers dans la tolérance temporelle, avec références de matériaux et révision. La portée est explicitement `all-facets` ou `declared-subset`. Un sous-ensemble déclaré ne certifie pas l'absence de collision ailleurs. La convention de balayage bilatéral ne modifie pas la convention de sonde de support orientée.

Calcul Float64 non certifié par intervalles. Aucun solveur d'impulsion, aucune admission dynamique, aucune collision continue de capsule, boîte, convexes généraux, rotation, accélération ni déformation. Les appels restent synchrones, bornés et indépendants d'Origins.

Qualification: 62 tests ciblés réussis, dont 512 trajectoires comparées à une minimisation indépendante de distance (12 impacts, tolérance temporelle 1e-8 s). Campagne générale interrompue au délai: 335 réussites et 2 ignorés observés, aucun échec observé avant interruption. RSL-04/05 reproduit séparément; la commande COMPOSITIO n'est pas corrigée.
