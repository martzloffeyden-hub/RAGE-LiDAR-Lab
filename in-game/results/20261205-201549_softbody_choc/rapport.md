# softbody_choc

Dossier : `20261205-201549_softbody_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H9.1** Chaque choc controle lance un crash virtuel de la cage, avec sondes d'empreinte | CONFIRMEE | en jeu |
| **H9.2** Ecrasement avant de la cage croissant et dans la bande de Campbell a 50 km/h (0,25-0,70 m ; contact reel ~44-49 km/h) | CONFIRMEE | en jeu |
| **H9.3** Tole : deformation lue par GET_VEHICLE_DEFORMATION_AT_POS nettement plus profonde avec le mod (>= 1,5x, >= 15 cm) a 50 km/h | CONFIRMEE | en jeu |
| **H9.4** Os : le pare-chocs avant recule avec la cage (>= 15 cm a 50 km/h) | CONFIRMEE | en jeu |
| **H9.5** Casses facon BeamNG a 50 km/h (vitre, serrure ou charniere), aucune a 15 km/h | CONFIRMEE | en jeu |
| **H9.6** Budget v2 : cout du mod p95 < 0,6 ms et max < 3 ms par image pendant les chocs | REFUTEE | en jeu |
| **H9.7** La deformation tient apres le choc (derive des pare-chocs et du coffre < 1 mm sur les 60 derniers ticks) | CONFIRMEE | en jeu |

- **H9.1** : {"frontal_15": [1.0, 9.0], "frontal_30": [1.0, 9.0], "frontal_50": [1.0, 9.0], "lateral_40": [3.0, 27.0], "arriere_30": [2.0, 18.0]}
- **H9.2** : {"frontal_15": 0.01849292527726871, "frontal_30": 0.208723947527105, "frontal_50": 0.40589858311268934}
- **H9.3** : {"sans_mod": {"max_m": 0.1078, "point_max": [0.7, 2.09, -0.57], "vecteur_max": [0.0, 0.0, 0.1078], "points_1cm": 40, "points": 196}, "avec_mod": {"max_m": 0.4541, "point_max": [-0.35, 2.09, 0.13], "vecteur_max": [0.0831, -0.4464, -0.0082], "points_1cm": 97, "points": 196}, "appels_bosses": 38.0}
- **H9.4** : {"repos_stable_mm": 0.0, "crete_m": 0.3374, "finale_m": 0.314, "angle_final_deg": 5.73, "angle_crete_deg": 9.23, "derive_fin_mm": 0.0, "oscillations": 4}
- **H9.5** : {"frontal_15": 0.0, "frontal_30": 0.0, "frontal_50": 2.0, "lateral_40": 0.0, "arriere_30": 0.0}
- **H9.6** : {"frontal_15": {"n": 239, "min": 0.0122, "max": 2.4305000000000003, "mean": 0.17992217573221755, "p50": 0.0786, "p95": 0.6714600000000001, "p100": 2.4305000000000003}, "frontal_30": {"n": 239, "min": 0.015300000000000001, "max": 1.0804, "mean": 0.20514351464435146, "p50": 0.0889, "p95": 0.65678, "p100": 1.0804}, "frontal_50": {"n": 239, "min": 0.0123, "max": 2.063, "mean": 0.22256276150627616, "p50": 0.0925, "p95": 0.69075, "p100": 2.063}, "lateral_40": {"n": 239, "min": 0.0135, "max": 2.0883000000000003, "mean": 0.2782251046025105, "p50": 0.0906, "p95": 0.9061199999999998, "p100": 2.0883000000000003}, "arriere_30": {"n": 239, "min": 0.0143, "max": 1.8292000000000002, "mean": 0.08439958158995817, "p50": 0.0609, "p95": 0.18605, "p100": 1.8292000000000002}}
- **H9.7** : {"frontal_15": 0.0, "frontal_30": 0.0, "frontal_50": 0.0, "lateral_40": 0.0, "arriere_30": 0.0}
