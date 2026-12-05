# admission

Dossier : `20261205-151923_admission`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H1.1** Le moteur admet au plus 10 requetes asynchrones dans une meme image (rafales de 64 et 256) | REFUTEE | en jeu |
| **H1.2** La limite est une reserve de requetes en vol (liberee a la lecture), pas un quota par image | NON TRANCHEE | en jeu |
| **H1.3** Une requete asynchrone non lue pendant une image est detruite (statut 0 a la premiere lecture a l'age >= 2) | CONFIRMEE | en jeu |
| **H1.4** Les requetes synchrones restent admises quand la reserve asynchrone est pleine | REFUTEE | en jeu |
| **H1.5** Une requete asynchrone lue a chaque image est prete a l'age 1 (une image) | CONFIRMEE | en jeu |

- **H1.1** : {"admises_rafale64": [9, 9, 9], "admises_rafale256": [9, 9, 9]}
- **H1.2** : {"sans_lecture_admises_par_tick": [[9, 0, 9, 0, 9, 0], [9, 0, 9, 0, 9, 0], [9, 0, 9, 0, 9, 0]], "avec_lecture_admises_par_tick": [[9, 9, 9, 9, 9, 9], [9, 9, 9, 9, 9, 9], [9, 9, 9, 9, 9, 9]]}
- **H1.3** : {"premieres_lectures": {"age0": {"0,1": 24}, "age1": {"1,2": 24}, "age2": {"2,0": 24}, "age3": {"3,0": 24}, "age5": {"5,0": 24}}, "age1_pretes": [24, 24], "age2_detruites": [24, 24], "age3_detruites": [24, 24]}
- **H1.4** : {"sync_admises_sur_8": [0, 0, 0]}
- **H1.5** : {"latences": {"1": 1836}, "n": 1836, "wilson_age1": [0.9979119941629756, 0.9999999999999999]}
