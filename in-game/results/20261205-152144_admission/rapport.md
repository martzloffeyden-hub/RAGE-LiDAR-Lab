# admission

Dossier : `20261205-152144_admission`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H1.2** La limite est une reserve de requetes en vol (liberee par la lecture ou par la destruction apres une image non lue), pas un quota par image | CONFIRMEE | en jeu |
| **H1.4** Les requetes synchrones restent admises quand la reserve asynchrone est pleine | REFUTEE | en jeu |
| **H1.6** Une requete synchrone occupe la meme reserve tant qu'elle n'est pas lue (lue aussitot : pas de limite pratique) | CONFIRMEE | en jeu |
| **H1.5** Une requete asynchrone lue a chaque image est prete a l'age 1 (une image) | CONFIRMEE | en jeu |

- **H1.2** : {"capacite": 9, "sans_lecture_admises_par_tick": [[9, 0, 9, 0, 9, 0], [9, 0, 9, 0, 9, 0], [9, 0, 9, 0, 9, 0]], "avec_lecture_admises_par_tick": [[9, 9, 9, 9, 9, 9], [9, 9, 9, 9, 9, 9], [9, 9, 9, 9, 9, 9]]}
- **H1.4** : {"sync_admises_sur_8": [0, 0, 0]}
- **H1.6** : {"sync_lus_admises_sur_64": [64, 64, 64], "sync_non_lus_admises_sur_20": [9, 9, 9]}
- **H1.5** : {"latences": {"1": 189}, "n": 189, "wilson_age1": [0.9800789871065165, 1.0]}
