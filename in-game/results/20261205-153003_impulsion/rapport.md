# impulsion

Dossier : `20261205-153003_impulsion`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H3.1** Impulsion native (types 1 et 3, scaleByMass faux) : dv = J/m avec m = masse de handling (J en kg.m/s) | REFUTEE | en jeu |
| **H3.2** scaleByMass vrai : dv = valeur passee (m/s), independamment de la masse | CONFIRMEE | en jeu |
| **H3.3** La reponse n'est pas visible dans le tick de l'appel mais entierement au tick suivant | CONFIRMEE | en jeu |
| **H3.4** Des decalages miroirs (+x/-x) produisent des vitesses de lacet opposees et egales ; les simulacres ne bougent pas | REFUTEE | en jeu |
| **H3.5** Une force (types 0 et 2) est integree sur toute la duree de l'image (dv = F*dt_image/m) | REFUTEE | en jeu |
| **H3.6** Une impulsion appliquee a l'origine de l'entite ne cree pas de rotation (origine = centre de masse) | REFUTEE | en jeu |

- **H3.1** : {"m_dv_sur_J": {"n": 12, "min": 0.49922895, "max": 0.9999571908333333, "mean": 0.957505872875, "p50": 0.999009597, "p95": 0.999942235875, "p99": 0.9999541998416667}, "n": 12}
- **H3.2** : {"dv_sur_valeur": [0.9987744, 0.9987408]}
- **H3.3** : {"(dv_meme_tick, dv_tick_suivant)": [[0.0, 1.6663463100002889], [0.0, 3.332816360001006], [0.0, 1.6666442200000116], [0.0, 1.6663333200003383], [0.0, 1.666374800000199], [0.0, 0.9997390000001577]], "n": 20}
- **H3.4** : {"miroirs": [{"cible": "voiture", "lacet_plus": 0.994261742, "lacet_moins": -0.994312167}, {"cible": "camion", "lacet_plus": 0.104906216, "lacet_moins": -0.05239708}], "dv_simulacres_max": 0.0}
- **H3.5** : {"forces": [{"cible": "voiture", "label": "force0_y_1tick", "dt_effectif_s": 0.01209226548, "duree_image_s": 0.0239465505, "rapport": 0.5049689925068748}, {"cible": "voiture", "label": "force0_y_10ticks", "dt_effectif_s": 0.012731622780000002, "duree_image_s": 0.02561799101818182, "rapport": 0.4969797503232789}, {"cible": "voiture", "label": "type2_y", "dt_effectif_s": 0.0108411435, "duree_image_s": 0.02302145, "rapport": 0.47091488589988906}, {"cible": "camion", "label": "force0_y_1tick", "dt_effectif_s": 0.011665693416666666, "duree_image_s": 0.023909800000000002, "rapport": 0.4879042658937618}, {"cible": "camion", "label": "force0_y_10ticks", "dt_effectif_s": 0.011147258283333333, "duree_image_s": 0.022806190909090914, "rapport": 0.48878211744206074}, {"cible": "camion", "label": "type2_y", "dt_effectif_s": 0.019044342166666665, "duree_image_s": 0.0307982506, "rapport": 0.6183579195458155}]}
- **H3.6** : {"rotation_monde_apres_impulsion_centre": {"voiture": [-0.294645041, 0.0, 0.0], "camion": [0.0, 0.0, 0.0]}}
