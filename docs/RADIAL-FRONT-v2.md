# Géométrie RADIAL-FRONT — HYDROS 1.0.8

Exports autonomes depuis `index.js` : `radialBand` (v1 conservée), `sweptRadialContact(band, from, to, until=1)`, `segmentBoxLength(from,to,box)`.

Positions XZ et rayons en mètres ; temps adimensionnel dans [0,1] ; `until` réduit l'intervalle de recherche lorsque la portée est atteinte avant la fin du pas. Le rayon varie linéairement de `inner` à `outer` sur cet intervalle. Résoudre l'égalité de distance au carré par un polynôme de degré au plus deux, filtrer les racines temporelles et le secteur (nord = -Z). Le premier contact valide renvoie `reached`, `fraction`, `distance`, `point`, `attenuation`; l'échec renvoie `{reached:false}`. Cas stationnaire/co-mobile, linéaire, tangence et bornes traités numériquement. Le facteur historique d'atténuation est une convention géométrique, non un bilan d'énergie. Calcul flottant avec marges locales, pas une preuve par intervalles.

`segmentBoxLength` utilise une intersection paramétrique de segment avec les deux bandes d'un rectangle XZ et renvoie la longueur à l'intérieur. Les contacts tangentiels de longueur nulle sont exclus ; aucune propriété matérielle n'est inventée. Les propriétés physiques ou conventions de transport sont à déclarer par l'hôte.

Aucune dépendance à ZETA, MORPHOS, COUPLING, ARKHÉ. Pas de solveur d'onde 3D, pas de réflexion ou de diffraction. `node --test tests/radial-front.test.js`.
