# vitesse_choc

Dossier : `20261213-125516_vitesse_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | CONFIRMEE | en jeu |
| **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE | en jeu |

- **H10.1** : {"essais": {"mur_300_3_ts1.0_r0": {"kmh": 295.8, "ret3": 0.9812, "exces3": -5.34, "dtv": 1.881}, "mur_500_3_ts1.0_r0": {"kmh": 489.4, "ret3": 0.0, "exces3": 124.36, "dtv": 2.351}, "mur_600_3_ts1.0_r0": {"kmh": 525.9, "ret3": 0.9641, "exces3": -7.58, "dtv": 3.901}, "mur_500_10_ts1.0_r0": {"kmh": 489.3, "ret3": 0.0, "exces3": 96.09, "dtv": 3.51}, "mur_300_3_ts1.0_r1": {"kmh": 296.6, "ret3": 0.9851, "exces3": -5.68, "dtv": 2.052}, "mur_500_3_ts1.0_r1": {"kmh": 489.4, "ret3": 0.9334, "exces3": -2.34, "dtv": 4.173}, "mur_600_3_ts1.0_r1": {"kmh": 525.3, "ret3": 0.9349, "exces3": -3.47, "dtv": 4.343}, "mur_500_10_ts1.0_r1": {"kmh": 490.8, "ret3": 0.0, "exces3": 96.37, "dtv": 3.125}}, "anormaux": ["mur_500_10_ts1.0_r0", "mur_500_10_ts1.0_r1", "mur_500_3_ts1.0_r0"]}
- **H10.4** : {"essais": {"arriere_300_0_ts1.0_r0": {"kmh": 295.4, "qdm3": 0.6935, "ret3": 0.4014, "ideal": 0.5625, "dummy": 0}, "arriere_500_0_ts1.0_r0": {"kmh": 489.5, "qdm3": 0.6966, "ret3": 0.4006, "ideal": 0.5625, "dummy": 0}, "arriere_300_0_ts1.0_r1": {"kmh": 295.8, "qdm3": 0.6936, "ret3": 0.3952, "ideal": 0.5625, "dummy": 0}, "arriere_500_0_ts1.0_r1": {"kmh": 489.1, "qdm3": 0.6925, "ret3": 0.3959, "ideal": 0.5625, "dummy": 0}}, "pertes": ["arriere_300_0_ts1.0_r0", "arriere_300_0_ts1.0_r1", "arriere_500_0_ts1.0_r0", "arriere_500_0_ts1.0_r1"]}
