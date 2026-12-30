# vitesse_choc

Dossier : `20261213-123026_vitesse_choc`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | CONFIRMEE | en jeu |
| **H10.2** La perte anormale depend du deplacement par pas (v x dt), pas de la vitesse : le bras ralenti x0,2 la supprime | NON TRANCHEE | en jeu |

- **H10.1** : {"essais": {"mur_300_3_ts1.0_r0": {"kmh": 293.3, "ret3": 0.9813, "exces3": -5.29, "dtv": 1.938}, "mur_500_3_ts1.0_r0": {"kmh": 485.8, "ret3": 0.3991, "exces3": 69.43, "dtv": 3.649}, "mur_500_3_ts0.2_r0": {"kmh": 486.3, "ret3": 0.0, "exces3": 123.07, "dtv": 0.134}}, "anormaux": ["mur_500_3_ts0.2_r0", "mur_500_3_ts1.0_r0"]}
- **H10.2** : {"ralenti": {"mur_500_3_ts0.2_r0": {"kmh": 486.3, "ret3": 0.0, "exces3": 123.07, "dtv": 0.134}}, "note": "verdict pose a la lecture, voir analyse"}
