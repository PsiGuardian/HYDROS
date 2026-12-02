# Contribuer à HYDROS

Lire DIRECTION.md, README.md, les contrats et AGENTS.md lorsqu’il existe. Développer par incréments testés et publier directement sur `main`, sans branche intermédiaire ni pull request. Ne jamais réécrire l’historique. Décrire le problème, l’autorité concernée, les invariants, les tests, les résultats négatifs et la compatibilité des sauvegardes. Une rupture d’API exige versionnement et note de migration. Les commits inter-dépôts doivent se référencer mutuellement et être validées dans un workspace de commits épinglés.

Exécuter `npm test` (Node.js >= 22.13 recommandé). ZETA, HYDROS et MORPHOS ont des suites natives ; les tests intégrés et les tests ARKHÉ/COUPLING nécessitent le workspace assemblé, avec les chemins exacts `ZETA`, `HYDROS`, `MORPHOS`, `Coupling`, `ARKHE`. Voir le guide d’intégration de COUPLING. Ne pas modifier les fixtures pour masquer une régression. Pas de secrets, de sauvegardes personnelles ou de ressources dont la redistribution est incertaine.

Les contributions originales sont proposées sous MIT. Conserver les notices des dépendances et ressources tierces.
