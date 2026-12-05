# softbody_choc

Dossier : `20261205-194123_softbody_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H7.1** SoftBody V detecte chaque choc controle (compteur de chocs publie en hausse) | CONFIRMEE | en jeu |
| **H7.0** Temoin sans mod : le moteur ne deplace pas lui-meme les os de carrosserie (< 5 mm) | CONFIRMEE | en jeu |
| **H7.2a** Choc frontal : l'avant (pare-chocs AV, capot) se deforme plus que l'arriere et les portes AR | CONFIRMEE | en jeu |
| **H7.3** La deformation frontale croit avec la vitesse (15 < 30 < 50 km/h) | NON TRANCHEE | en jeu |
| **H7.4** La deformation tient apres le choc : derive < 1 mm sur les 60 derniers ticks (os ecrases par le jeu rendus au jeu) | CONFIRMEE | en jeu |
| **H7.7** Deformation plastique visible : le vehicule lance a >= 30 km/h garde au moins 1 cm (ou 1 deg) de deformation | CONFIRMEE | en jeu |
| **H7.5** Vibration amortie visible : au moins un os oscille (>= 2 changements de sens) apres le choc | CONFIRMEE | en jeu |
| **H7.6** Budget : cout du mod par image p95 < 0,5 ms et max < 2 ms pendant les chocs | CONFIRMEE | en jeu |

- **H7.1** : {"frontal_50": 1}
- **H7.0** : {"0:bonnet": 0.0, "0:boot": 0.0, "0:door_dside_f": 0.0, "0:door_pside_f": 0.0, "0:bumper_f": 0.0, "0:bumper_r": 0.0}
- **H7.2a** : {"avant": {"frontal_50": 0.45330000000000004}, "arriere": {"frontal_50": 0.0}}
- **H7.3** : {"frontal_50": 0.45330000000000004}
- **H7.4** : {"derive_mm": {"frontal_50": 0.0}, "poses_ecrasees_par_le_jeu": {"frontal_50": 0}}
- **H7.7** : {"vehicule_lance": {"frontal_50": 0.45330000000000004}, "vehicule_heurte": {}}
- **H7.5** : {"frontal_50": 2}
- **H7.6** : {"frontal_50": {"n": 239, "min": 0.012, "max": 1.0873000000000002, "mean": 0.08990083682008368, "p50": 0.065, "p95": 0.23449999999999996, "p100": 1.0873000000000002}}
