# portee_collision

Dossier : `20261205-153358_portee_collision`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H4.1-city** La collision statique n'est disponible que dans un rayon borne autour du joueur (chaud, joueur au centre) | REFUTEE | en jeu |
| **H4.2-city** Apres teleportation, la collision proche (<=100 m) atteint 90 % en moins de 2 s (echantillons de 15 ticks) | CONFIRMEE | en jeu |
| **H4.3-city** SET_FOCUS_POS_AND_VEL deplace le centre de streaming de la collision (joueur a l'ecart) | NON TRANCHEE | en jeu |
| **H4.4-city** GET_GROUND_Z_FOR_3D_COORD reussit exactement la ou un rayon vertical touche (meme collision) | CONFIRMEE | en jeu |
| **H4.1-desert** La collision statique n'est disponible que dans un rayon borne autour du joueur (chaud, joueur au centre) | REFUTEE | en jeu |
| **H4.2-desert** Apres teleportation, la collision proche (<=100 m) atteint 90 % en moins de 2 s (echantillons de 15 ticks) | CONFIRMEE | en jeu |
| **H4.3-desert** SET_FOCUS_POS_AND_VEL deplace le centre de streaming de la collision (joueur a l'ecart) | NON TRANCHEE | en jeu |
| **H4.4-desert** GET_GROUND_Z_FOR_3D_COORD reussit exactement la ou un rayon vertical touche (meme collision) | CONFIRMEE | en jeu |

- **H4.1-city** : {"fraction_touchee_par_rayon_m": {"25.0": 1.0, "50.0": 1.0, "100.0": 1.0, "150.0": 1.0, "200.0": 1.0, "250.0": 1.0, "300.0": 1.0, "400.0": 1.0, "500.0": 1.0, "700.0": NaN, "1000.0": NaN, "1500.0": 1.0}, "R90_m": 1500.0}
- **H4.2-city** : {"echantillon_90pc_par_rayon (x15 ticks)": {"25.0": 0, "50.0": 0, "100.0": 0, "150.0": 0, "200.0": 0, "250.0": 0, "300.0": 0, "400.0": 0, "500.0": 0, "700.0": null, "1000.0": null, "1500.0": 0}, "debut": {"25.0": 16, "50.0": 16, "100.0": 16, "150.0": 16, "200.0": 16, "250.0": 16, "300.0": 16, "400.0": 11, "500.0": 2, "700.0": 0, "1000.0": 0, "1500.0": 1}}
- **H4.3-city** : {"focus": {"25.0": 1.0, "50.0": 1.0, "100.0": 1.0, "150.0": 1.0, "200.0": 1.0, "250.0": 1.0, "300.0": 1.0, "400.0": 1.0, "500.0": 1.0, "700.0": NaN, "1000.0": NaN, "1500.0": 1.0}, "sans_focus": {"25.0": 1.0, "50.0": 1.0, "100.0": 1.0, "150.0": 1.0, "200.0": 1.0, "250.0": 1.0, "300.0": 1.0, "400.0": 1.0, "500.0": 1.0, "700.0": NaN, "1000.0": NaN, "1500.0": 1.0}}
- **H4.4-city** : {"(sol, rayon) par rayon": {"25.0": [16, 16], "50.0": [16, 16], "100.0": [16, 16], "150.0": [16, 16], "200.0": [16, 16], "250.0": [16, 16], "300.0": [16, 16], "400.0": [11, 11], "500.0": [2, 2], "700.0": [0, 0], "1000.0": [0, 0], "1500.0": [1, 1]}}
- **H4.1-desert** : {"fraction_touchee_par_rayon_m": {"25.0": 1.0, "50.0": 1.0, "100.0": 1.0, "150.0": 1.0, "200.0": 1.0, "250.0": 1.0, "300.0": 1.0, "400.0": 1.0, "500.0": NaN, "700.0": NaN, "1000.0": NaN, "1500.0": NaN}, "R90_m": 400.0}
- **H4.2-desert** : {"echantillon_90pc_par_rayon (x15 ticks)": {"25.0": 1, "50.0": 1, "100.0": 1, "150.0": 1, "200.0": 1, "250.0": 1, "300.0": 1, "400.0": 1, "500.0": null, "700.0": null, "1000.0": null, "1500.0": null}, "debut": {"25.0": 0, "50.0": 0, "100.0": 0, "150.0": 0, "200.0": 0, "250.0": 0, "300.0": 0, "400.0": 0, "500.0": 0, "700.0": 0, "1000.0": 0, "1500.0": 0}}
- **H4.3-desert** : {"focus": {"25.0": 1.0, "50.0": 1.0, "100.0": 1.0, "150.0": 1.0, "200.0": 1.0, "250.0": 1.0, "300.0": 1.0, "400.0": 1.0, "500.0": NaN, "700.0": NaN, "1000.0": NaN, "1500.0": NaN}, "sans_focus": {"25.0": 1.0, "50.0": 1.0, "100.0": 1.0, "150.0": 1.0, "200.0": 1.0, "250.0": 1.0, "300.0": 1.0, "400.0": 1.0, "500.0": NaN, "700.0": NaN, "1000.0": NaN, "1500.0": NaN}}
- **H4.4-desert** : {"(sol, rayon) par rayon": {"25.0": [16, 16], "50.0": [16, 16], "100.0": [16, 16], "150.0": [16, 16], "200.0": [9, 9], "250.0": [6, 6], "300.0": [4, 4], "400.0": [1, 1], "500.0": [0, 0], "700.0": [0, 0], "1000.0": [0, 0], "1500.0": [0, 0]}}
