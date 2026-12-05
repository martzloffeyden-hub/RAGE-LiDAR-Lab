# softbody_choc

Dossier : `20261205-192955_softbody_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H7.1** SoftBody V detecte chaque choc controle (compteur de chocs publie en hausse) | CONFIRMEE | en jeu |
| **H7.0** Temoin sans mod : le moteur ne deplace pas lui-meme les os de carrosserie (< 5 mm) | CONFIRMEE | en jeu |
| **H7.2a** Choc frontal : l'avant (pare-chocs AV, capot) se deforme plus que l'arriere et les portes AR | CONFIRMEE | en jeu |
| **H7.3** La deformation frontale croit avec la vitesse (15 < 30 < 50 km/h) | CONFIRMEE | en jeu |
| **H7.2b** Choc lateral : les portes du cote heurte (conducteur) se deforment plus que celles de l'autre cote | CONFIRMEE | en jeu |
| **H7.2c** Choc arriere : pare-chocs AR et coffre du vehicule heurte plus deformes que son avant | CONFIRMEE | en jeu |
| **H7.4** La deformation tient apres le choc : derive < 1 mm sur les 60 derniers ticks (os ecrases par le jeu rendus au jeu) | CONFIRMEE | en jeu |
| **H7.7** Deformation plastique visible : le vehicule lance a >= 30 km/h garde au moins 1 cm (ou 1 deg) de deformation | CONFIRMEE | en jeu |
| **H7.5** Vibration amortie visible : au moins un os oscille (>= 2 changements de sens) apres le choc | CONFIRMEE | en jeu |
| **H7.6** Budget : cout du mod par image p95 < 0,5 ms et max < 2 ms pendant les chocs | REFUTEE | en jeu |

- **H7.1** : {"frontal_15": 1, "frontal_30": 1, "frontal_50": 1, "lateral_40": 4, "arriere_30": 2}
- **H7.0** : {"0:bonnet": 0.0001, "0:boot": 0.0, "0:door_dside_f": 0.0, "0:door_pside_f": 0.0, "0:bumper_f": 0.0, "0:bumper_r": 0.0}
- **H7.2a** : {"avant": {"frontal_15": 0.0025, "frontal_30": 0.036, "frontal_50": 0.06670000000000001}, "arriere": {"frontal_15": 0.0, "frontal_30": 0.0, "frontal_50": 0.0}}
- **H7.3** : {"frontal_15": 0.0025, "frontal_30": 0.036, "frontal_50": 0.06670000000000001}
- **H7.2b** : {"cote_heurte": 0.0146, "autre_cote": 0.0}
- **H7.2c** : {"arriere": 0.0286, "avant": 0.0}
- **H7.4** : {"derive_mm": {"frontal_15": 0.0, "frontal_30": 0.0, "frontal_50": 0.0, "lateral_40": 0.0, "arriere_30": 0.0}, "poses_ecrasees_par_le_jeu": {"frontal_15": 0, "frontal_30": 0, "frontal_50": 2, "lateral_40": 4, "arriere_30": 4}}
- **H7.7** : {"vehicule_lance": {"frontal_15": 0.0025, "frontal_30": 0.036, "frontal_50": 0.06670000000000001, "lateral_40": 0.0132, "arriere_30": 0.0288}, "vehicule_heurte": {"lateral_40": 0.0146, "arriere_30": 0.0286}}
- **H7.5** : {"frontal_15": 2, "frontal_30": 4, "frontal_50": 3, "lateral_40": 5, "arriere_30": 3}
- **H7.6** : {"frontal_15": {"n": 239, "min": 0.0123, "max": 10.1614, "mean": 0.12854560669456067, "p50": 0.0545, "p95": 0.21299999999999994, "p100": 10.1614}, "frontal_30": {"n": 239, "min": 0.0117, "max": 1.9914, "mean": 0.09328619246861924, "p50": 0.0613, "p95": 0.21400999999999995, "p100": 1.9914}, "frontal_50": {"n": 239, "min": 0.0125, "max": 0.9092, "mean": 0.07659121338912134, "p50": 0.0489, "p95": 0.2014, "p100": 0.9092}, "lateral_40": {"n": 239, "min": 0.013300000000000001, "max": 0.9237000000000001, "mean": 0.11385313807531382, "p50": 0.0699, "p95": 0.32559999999999995, "p100": 0.9237000000000001}, "arriere_30": {"n": 239, "min": 0.0142, "max": 0.5723, "mean": 0.09370836820083683, "p50": 0.056900000000000006, "p95": 0.3081399999999999, "p100": 0.5723}}
