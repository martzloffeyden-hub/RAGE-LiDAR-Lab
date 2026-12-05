# lidar_autotest

Dossier : `20261205-154510_lidar_autotest`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H6.1** La revision du 3 decembre se charge en jeu et termine les 18 etapes de l'autotest sans exception | CONFIRMEE | en jeu |
| **H6.2** Chaque etape active de la revision a 100 % de sondes valides (lots synchrones complets) | CONFIRMEE | en jeu |
| **H6.3** Le benchmark asynchrone revise ne compte plus de resultat detruit comme pret : lances = valides, invalides = 0 | CONFIRMEE | en jeu |
| **H6.4** Pas de regression de debit : mediane du rapport tirs/s (revision / 24 novembre) >= 0,8 sur les etapes communes | REFUTEE | en jeu |

- **H6.1** : {"etapes": 18, "fin": true, "erreurs": []}
- **H6.2** : {"sondes_ok_min": 100, "n": 17}
- **H6.3** : {"(lances, valides, invalides, non_resolus)": [[10, 10, 0, 0], [10, 10, 0, 0], [10, 10, 0, 0], [10, 10, 0, 0]], "historique": ["23:57:07 BENCH2 sync 1 sondes/image : 0.43 ms/image (432.4 us/sonde)", "23:57:07 BENCH2 sync 8 sondes/image : 1.79 ms/image (223.3 us/sonde)", "23:57:07 BENCH2 sync 32 sondes/image : 4.54 ms/image (141.7 us/sonde)", "23:57:08 BENCH2 sync 128 sondes/image : 8.14 ms/image (63.6 us/sonde)"]}
- **H6.4** : {"rapport": {"n": 17, "min": 0.3396103896103896, "max": 1.1885714285714286, "mean": 0.7533865608227911, "p50": 0.7655954631379962, "p95": 1.0882234506837358, "p99": 1.16850183299389}, "etapes_communes": 18, "ips_revision": {"n": 18, "min": 17.0, "max": 36.0, "mean": 25.555555555555557, "p50": 25.0, "p95": 34.3, "p99": 35.66}, "ips_historique": {"n": 18, "min": 16.0, "max": 33.0, "mean": 24.166666666666668, "p50": 25.0, "p95": 29.599999999999994, "p99": 32.31999999999999}}
