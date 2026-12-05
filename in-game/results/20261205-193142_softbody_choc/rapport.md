# softbody_choc

Dossier : `20261205-193142_softbody_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H7.1** SoftBody V detecte chaque choc controle (compteur de chocs publie en hausse) | CONFIRMEE | en jeu |
| **H7.0** Temoin sans mod : le moteur ne deplace pas lui-meme les os de carrosserie (< 5 mm) | CONFIRMEE | en jeu |
| **H7.2a** Choc frontal : l'avant (pare-chocs AV, capot) se deforme plus que l'arriere et les portes AR | CONFIRMEE | en jeu |
| **H7.3** La deformation frontale croit avec la vitesse (15 < 30 < 50 km/h) | CONFIRMEE | en jeu |
| **H7.2b** Choc lateral : les portes du cote heurte (conducteur) se deforment plus que celles de l'autre cote | CONFIRMEE | en jeu |
| **H7.2c** Choc arriere : pare-chocs AR et coffre du vehicule heurte plus deformes que son avant | CONFIRMEE | en jeu |
| **H7.4** La deformation tient apres le choc : derive < 1 mm sur les 60 derniers ticks (os ecrases par le jeu rendus au jeu) | CONFIRMEE | en jeu |
| **H7.7** Deformation plastique visible : le vehicule lance a >= 30 km/h garde au moins 1 cm (ou 1 deg) de deformation | REFUTEE | en jeu |
| **H7.5** Vibration amortie visible : au moins un os oscille (>= 2 changements de sens) apres le choc | CONFIRMEE | en jeu |
| **H7.6** Budget : cout du mod par image p95 < 0,5 ms et max < 2 ms pendant les chocs | CONFIRMEE | en jeu |

- **H7.1** : {"frontal_15": 2, "frontal_30": 1, "frontal_50": 1, "lateral_40": 2, "arriere_30": 2}
- **H7.0** : {"0:bonnet": 0.0001, "0:boot": 0.0, "0:door_dside_f": 0.0, "0:door_pside_f": 0.0, "0:bumper_f": 0.0, "0:bumper_r": 0.0}
- **H7.2a** : {"avant": {"frontal_15": 0.0, "frontal_30": 0.031000000000000003, "frontal_50": 0.0795}, "arriere": {"frontal_15": 0.0, "frontal_30": 0.0, "frontal_50": 0.0}}
- **H7.3** : {"frontal_15": 0.0, "frontal_30": 0.031000000000000003, "frontal_50": 0.0795}
- **H7.2b** : {"cote_heurte": 0.0149, "autre_cote": 0.0}
- **H7.2c** : {"arriere": 0.0286, "avant": 0.0}
- **H7.4** : {"derive_mm": {"frontal_15": 0.0, "frontal_30": 0.0, "frontal_50": 0.0, "lateral_40": 0.0, "arriere_30": 0.0}, "poses_ecrasees_par_le_jeu": {"frontal_15": 0, "frontal_30": 2, "frontal_50": 2, "lateral_40": 4, "arriere_30": 2}}
- **H7.7** : {"vehicule_lance": {"frontal_15": 0.0, "frontal_30": 0.031000000000000003, "frontal_50": 0.0795, "lateral_40": 0.0142, "arriere_30": 0.0036}, "vehicule_heurte": {"lateral_40": 0.0149, "arriere_30": 0.0286}}
- **H7.5** : {"frontal_15": 4, "frontal_30": 3, "frontal_50": 3, "lateral_40": 3, "arriere_30": 3}
- **H7.6** : {"frontal_15": {"n": 239, "min": 0.0098, "max": 0.7892, "mean": 0.08637322175732218, "p50": 0.054, "p95": 0.24931, "p100": 0.7892}, "frontal_30": {"n": 239, "min": 0.0109, "max": 0.7469, "mean": 0.09265062761506276, "p50": 0.0651, "p95": 0.25107999999999997, "p100": 0.7469}, "frontal_50": {"n": 239, "min": 0.010400000000000001, "max": 0.5551, "mean": 0.08725146443514643, "p50": 0.051800000000000006, "p95": 0.25763, "p100": 0.5551}, "lateral_40": {"n": 239, "min": 0.0142, "max": 0.8338, "mean": 0.11221297071129709, "p50": 0.0603, "p95": 0.40870999999999996, "p100": 0.8338}, "arriere_30": {"n": 239, "min": 0.0109, "max": 0.776, "mean": 0.10654435146443515, "p50": 0.054700000000000006, "p95": 0.4051699999999999, "p100": 0.776}}
