# vitesse_choc

Dossier : `20261213-124249_vitesse_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | CONFIRMEE | en jeu |
| **H10.2** La perte anormale depend du deplacement par pas (v x dt), pas de la vitesse : le bras ralenti x0,2 la supprime | NON TRANCHEE | en jeu |

- **H10.1** : {"essais": {"mur_300_3_ts1.0_r0": {"kmh": 295.8, "ret3": 0.0, "exces3": 75.17, "dtv": 1.908}, "mur_500_3_ts1.0_r0": {"kmh": 491.0, "ret3": 0.9319, "exces3": -2.16, "dtv": 3.227}, "mur_600_3_ts1.0_r0": {"kmh": 525.3, "ret3": 0.9768, "exces3": -9.45, "dtv": 2.501}, "mur_500_10_ts1.0_r0": {"kmh": 490.0, "ret3": 0.0, "exces3": 96.22, "dtv": 2.992}, "mur_500_3_ts0.2_r0": {"kmh": 490.8, "ret3": 0.0, "exces3": 124.68, "dtv": 0.146}}, "anormaux": ["mur_300_3_ts1.0_r0", "mur_500_10_ts1.0_r0", "mur_500_3_ts0.2_r0"]}
- **H10.2** : {"ralenti": {"mur_500_3_ts0.2_r0": {"kmh": 490.8, "ret3": 0.0, "exces3": 124.68, "dtv": 0.146}}, "note": "verdict pose a la lecture, voir analyse"}
