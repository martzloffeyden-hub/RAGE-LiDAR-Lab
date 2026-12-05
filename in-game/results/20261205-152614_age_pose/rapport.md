# age_pose

Dossier : `20261205-152614_age_pose`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H2.1** Sonde synchrone emise apres SET_ENTITY_COORDS : elle voit la pose posee dans le meme tick (dt=0) | CONFIRMEE | en jeu |
| **H2.2** Sonde asynchrone emise apres le deplacement : le resultat (lu au tick suivant) correspond a la pose du tick d'emission (dt=0) | CONFIRMEE | en jeu |
| **H2.3** Sonde synchrone emise AVANT le deplacement du tick : elle voit la pose precedente (dt=-1) | CONFIRMEE | en jeu |
| **H2.4** Sonde asynchrone emise AVANT le deplacement du tick : elle est evaluee sur l'etat de fin de tick (dt=0) et non a l'emission (dt=-1) | CONFIRMEE | en jeu |
| **H2.5** Mouvement physique (vitesse) : la sonde synchrone voit la pose lue par le script au meme tick (dt=0) | CONFIRMEE | en jeu |
| **H2.6** Mouvement physique (vitesse) : la sonde asynchrone voit la pose du tick d'emission (dt=0), pas celle du tick de lecture | CONFIRMEE | en jeu |

- **H2.1** : {"dt": {"0": 335}, "n": 335, "wilson": [0.9886625491084918, 0.9999999999999999]}
- **H2.2** : {"dt": {"0": 335}, "n": 335, "wilson": [0.9886625491084918, 0.9999999999999999]}
- **H2.3** : {"dt": {"-1": 114}, "n": 114, "wilson": [0.9674003068525885, 1.0]}
- **H2.4** : {"dt": {"-1": 5, "0": 108}, "n": 113, "wilson": [0.90058093130631, 0.9809544122699507]}
- **H2.5** : {"dt": {"0": 341}, "n": 341, "wilson": [0.9888598127372102, 0.9999999999999999]}
- **H2.6** : {"dt": {"0": 341}, "n": 341, "wilson": [0.9888598127372102, 0.9999999999999999]}
