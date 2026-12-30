# Banc en jeu RAGE-LiDAR-Lab

Infrastructure d'expérimentation automatisée dans GTA V Legacy 1.0.3889.0, mode histoire hors ligne. Un agent SHVDN3 exécute des protocoles image par image dans le jeu. Un script Python les commande, rapatrie les données brutes, les analyse et rend un verdict chiffré par hypothèse. Les premières mesures en jeu du laboratoire ont été faites le 5 décembre 2026, à partir de ce banc.

## Architecture

```
Python (ragelab.py)                          GTA V (scripts\)
  ragelab/experiments.py  protocoles   --->  RageLabAgent.dll  coroutines image par image
  ragelab/mailbox.py      cmd_<id>.json ---> scripts\RageLab\mailbox\   (écriture atomique)
                          res_<id>.json <---
  ragelab/session.py      empreinte, verdicts  scripts\RageLab\runs\<essai>\*.csv  -> resultats\<essai>\raw\
  ragelab/game.py         processus, focus, battement de cœur (heartbeat.json, 2 Hz)
  ragelab/install.py      déploiement réversible (manifeste SHA-256 + sauvegarde)
```

- **Agent** (`agent/*.cs`, C# 5, compilé sans aucun avertissement) : il lit la boîte aux lettres toutes les 50 ms. Les commandes longues sont des coroutines exécutées une image à la fois sur le thread du jeu. Chaque mesure porte un horodatage `tick, frame, game_ms, qpc`. Il supprime ses entités en fin de commande, et son verrou de scène coupe la population ambiante et l'avis de recherche.
- **Tampons à sentinelles** : les résultats de `GET_SHAPE_TEST_RESULT` sont lus dans un tampon prérempli de `0xCD`. La colonne `written` indique quels champs le moteur a réellement écrits.
- **Rechargement à chaud** : `python ragelab.py hot` recompile, redéploie et appelle `ScriptHookVDotNet.Reload()` par réflexion depuis l'agent. Le code change sans redémarrer le jeu. Ce mécanisme a été vérifié cinq fois en jeu.
- **Focus** : le profil graphique a `PauseOnFocusLoss=1`, donc le jeu se fige s'il perd le focus. Le client détecte un battement de cœur figé et remet la fenêtre au premier plan.

## Utilisation

```powershell
cd <lab>/in-game
python ragelab.py install            # compile et déploie l'agent (GTA fermé)
python ragelab.py launch             # lance GTA V par Steam ; cliquer « Mode histoire », l'agent est détecté seul
python ragelab.py run --list         # protocoles disponibles
python ragelab.py run admission --reps 3 --param site=\"city\"
python ragelab.py campaign campagnes\campagne-2026-12-05.json
python ragelab.py synthese           # tous les verdicts -> resultats\SYNTHESE.md
python ragelab.py rollback --all     # retire tout ce que le banc a installé (GTA fermé)
```

Chaque essai écrit `resultats/<date>_<protocole>/` : `environnement.json` (empreintes de GTA5.exe, SHV, SHVDN et de l'agent, réglages graphiques, profil de mods, scripts actifs), `raw/` (CSV de l'agent), `analyse.json`, `rapport.md` et `journal.txt`. Les essais remplacés ou mal analysés sont conservés dans `resultats/_echecs_et_premiers_essais/`.

| Protocole | Mesure |
|---|---|
| `horloge` | Relation tick de script / image RAGE / temps de jeu / horloge hôte |
| `admission` | 15 bras : admission, réserve, destruction et latence des requêtes de forme asynchrones et synchrones |
| `age_pose` | Pose de la cible vue par les sondes sync/async (statique, cinématique, physique ; voiture, conteneur) |
| `impulsion` | Unités, délai, gain, décalages miroirs et échelle de masse de `APPLY_FORCE_TO_ENTITY` sur corps libre |
| `impulsion_fps` | Gain d'impulsion selon la durée d'image, avec ou sans correction |
| `portee_collision` | Collision statique chargée sur des anneaux de 25 à 1500 m (froid, chaud, focus) |
| `verite_portee` | Vérité terrain : géométrie présente sur place mais invisible depuis le centre |
| `pose_os` | Pose d'os par instance, persistance, collision et rendu (captures d'écran par phase) |
| `lidar_autotest` | Déploie la révision LiDAR V, active temporairement son autotest (18 étapes et benchmarks), restaure l'INI et compare à l'exécution du 24 novembre |
| `softbody_choc` | SoftBody V (`<softbody-v>`) : chocs contrôlés (frontal 15/30/50 km/h contre conteneur figé, latéral 40, arrière 30, témoin sans mod), déformation lue sur les os, persistance, vibration et coût par image |
| `degats_natifs` | Réponse de `SET_VEHICLE_DAMAGE` (dégât, rayon, point, focus, multiplicateur de handling) lue par `GET_VEHICLE_DEFORMATION_AT_POS` sur une grille de surface, véhicule neuf à chaque opération |

## Sécurité et réversibilité

- Le banc n'écrit que dans le dossier du jeu actif. L'installation de secours `Grand Theft Auto V - MAIN SAFE` est refusée par construction (`install._guard`).
- Fichiers ajoutés : `scripts\RageLabAgent.dll` et le dossier `scripts\RageLab\` (boîte aux lettres, journaux, données). `scripts\LidarV.dll` est remplacé par la révision du 3 décembre (`installations/20261205-154510_lidarv-rev20261203`, ancienne DLL sauvegardée). L'INI de LiDAR V a été restaurée à l'identique après l'autotest. Chaque déploiement est inscrit dans `installations/<date>/manifest.json`. `rollback` rétablit l'état antérieur et conserve une copie de tout fichier modifié après l'installation.
- L'agent est inactif sans commande. Il ne modifie ni mod tiers, ni réglage du jeu, ni fichier de `Documents`.

## Résultats du 5 décembre 2026

Profil « GTA normal (presque vanilla) ». Le jeu tournait à environ 29 images/s, de 45 à 60 avec une caméra scriptée. Les dossiers cités se trouvent sous `resultats/`.

### Démontré en jeu

| # | Résultat | Effectif | Preuve |
|---|---|---|---|
| E0 | Un tick de script SHVDN correspond exactement à une image RAGE. Image médiane 34,2 ms (p95 46 ms). Temps de jeu et horloge hôte s'accordent à 1,2 ms (médiane) | 599/599 ticks | `151853_horloge` |
| E1 | **La réserve de requêtes de forme compte 10 places nominales.** Pendant la première heure de session, il n'en restait que 9 (rafales de 64 et 256 : 9 admises, stable à travers 5 rechargements SHVDN, à LSIA comme en ville). Après le remplacement de LiDAR V et son autotest, 10 places sont disponibles pour l'agent comme pour LiDAR V | 9/9 rafales à 9 ; puis 2/2 à 10 et 4/4 à 10 (LiDAR V) | `151923_admission`, `152130`, `152144`, `154831_admission`, `154510_lidar_autotest` |
| E1 | La limite porte sur les requêtes en vol, pas sur l'image. Sans lecture, le schéma est 9, 0, 9, 0, 9, 0 ; avec lecture, 9 à chaque image | 9/9 essais par bras | idem |
| E1 | Une requête asynchrone n'est **jamais prête dans son image** (statut 1). Elle est **prête à l'image suivante** et **détruite si elle n'est pas lue à cette image** (statut 0 dès l'âge 2) | 24/24 à chaque âge ; 72/72 détruites ; 2214/2214 latences à 1 image | `151923_admission` |
| E1 | **Les sondes synchrones sont refusées (handle 0) quand la réserve est pleine.** Lue aussitôt, une sonde synchrone libère sa place (64/64) ; non lue, elle l'occupe (9/20) | 0/72 synchrones admises en réserve pleine | `152130`, `152144` |
| E2 | Une sonde synchrone voit la pose posée par `SET_ENTITY_COORDS` dans le même tick (dt = 0). Émise avant le déplacement, elle voit la pose précédente | 335/335 ; 114/114 | `152614_age_pose` |
| E2 | **Une sonde asynchrone émise avant le déplacement est évaluée sur l'état de fin de tick**, pas à l'émission | 108/113 (5 à dt = −1) | idem |
| E2 | En mouvement physique (8 et 20 m/s, voiture et conteneur), les sondes sync et async voient la pose lue par le script au tick d'émission : **aucun retard de pose** | 341/341 sync, 341/341 async | idem |
| E2 | **Sur un raté, le moteur n'écrit que le drapeau d'impact.** Position, normale et entité restent celles du tampon précédent. Sur un impact, les quatre champs sont écrits | 9552/9552 ratés ; 3184/3184 impacts | idem, colonne `written` |
| E3 | Impulsion native (types 1 et 3) : **Δv = J/m** avec m = masse de handling (Blista 1200 kg, Mule 5500 kg), linéaire en J. Avec `scaleByMass`, Δv égale la valeur passée en m/s | m·Δv/J = 0,999–1,000 sur images > 1/60 s | `152757`, `153003_impulsion` |
| E3 | La réponse est **nulle dans le tick de l'appel** et complète au tick suivant. Les simulacres restent immobiles. Les décalages miroirs donnent des lacets opposés (±0,994 rad/s Blista, ±0,105 Mule) | 22 impulsions par essai, 2 essais | idem |
| E3 | L'origine de la Blista n'est pas son centre de masse : une impulsion à l'origine crée un tangage de −0,294 rad/s. Pas d'effet sur la Mule | 2 véhicules × 2 essais | idem |
| E3 | Une force (types 0 et 2) n'agit que 10,8 à 11,8 ms par appel pour des images de 21 à 23 ms (rapport ≈ 0,5) | 8 essais | idem |
| E3b | **Anomalie : le gain d'impulsion vaut exactement 0,5 si `GET_FRAME_TIME` du tick ≤ 1/60 s, et 1,0 au-delà.** Seuil entre 16,66 et 16,67 ms, séparation parfaite | 80/80, puis 30/30 sur un essai indépendant | `153131_impulsion_fps`, `153325` |
| E3b | **Correction validée** : doubler J quand `GET_FRAME_TIME` ≤ 1/60 s rend Δv = J/m quelle que soit la durée d'image | 80/80 conformes (72 images courtes, 8 longues) | `153254_impulsion_fps` |
| E4 | Désert jamais visité : après téléportation, la collision atteint 100 % jusqu'à 400 m dès le deuxième échantillon (≈ 0,4 s). `GET_GROUND_Z_FOR_3D_COORD` réussit exactement là où un rayon vertical touche | 16/16 azimuts par rayon | `153358_portee_collision` |
| E6 | **La révision LiDAR V du 3 décembre fonctionne en jeu** : 18/18 étapes sans exception, 100 % de sondes valides à chaque étape. Le benchmark asynchrone est propre : 10 lancées = 10 valides, 0 détruite, 0 non résolue. Les lots synchrones de 1 à 512 sondes sont tous valides (8/8) | 18 étapes ; 4 rafales ; 5 tailles de lot | `154510_lidar_autotest` |
| E5 | **Actionneur de rendu SoftBody** : une pose d'os (`EntityBone.PoseMatrix`, capot +0,45 m) déplace le rendu du seul véhicule posé. Le jumeau reste inchangé. La pose persiste sans être réappliquée et revient à l'identique à la remise en état | 17 282 pixels modifiés sur le véhicule posé, 43 sur le jumeau, 8 à 11 après remise en état ; 150 ticks par phase | `155940_pose_os` |
| E4b | **La collision statique n'est chargée que dans un rayon borné, entre 400 et 700 m.** 7 points de relief réel à 700–1000 m sont touchés sur place mais jamais depuis le centre | 7/7 | `153544_verite_portee` |
| E7 | **SoftBody V jouable** : chaque choc contrôlé est détecté (GTA étale un choc sur 4 à 5 images, d'où un cumul de Δv par événement). Pare-chocs enfoncé de 3,0 cm à 30 km/h et 5,8 cm à 50 km/h (croissant, 0 à 15 km/h), côté heurté en latéral, arrière en arrière ; déformation stable (dérive < 1 mm) ; vibration amortie ; coût du mod p95 ≤ 0,41 ms, max ≤ 0,83 ms par image pendant les chocs. Témoin sans mod : os immobiles (< 5 mm) sauf le capot que GTA fait sauter. Le jeu écrase la pose des pièces qu'il anime (capot ou porte endommagés) : le mod les lui rend | 9/10 hypothèses, 6 scénarios × 2 essais finaux ; H7.7 (≥ 1 cm sur le véhicule lancé) tient en frontal et latéral mais varie en choc arrière voiture contre voiture (0,4 à 2,9 cm) | `192955_softbody_choc`, `193142_softbody_choc` |
| E8 | **Déformation native** : `SET_VEHICLE_DAMAGE` ne dépend que du produit P = dégât × rayon (même profondeur et même empreinte pour 100×25 et 25×100). Rien sous P ≈ 600 ; 2,75 cm à 2 500 ; 13 cm à 10 000 ; 22 cm à 20 000 ; plafond 27,3 cm. Appels répétés additifs (3 × 1,85 → 5,56 cm). Réponse ~3× moindre sur le flanc, ~15× sur le toit. `DeformationDamageMultiplier = 0` coupe aussi la native. Un rayon de 0,6 ne déforme rien jusqu'à un dégât de 1 600 (0,5 mm). Un vrai choc à 50 km/h laisse 7 à 11 cm au plus | 29 opérations + 6 variantes ; grille de 196 à 500 points | `194028`, `194335_degats_natifs`, `194123_softbody_choc` |
| E9 | **SoftBody V 2 (cage façon BeamNG)** : crash virtuel à chaque choc (sondes asynchrones d'empreinte, une voiture par image), écrasement avant 1,8 / 21 / 41 cm à 15 / 30 / 50 km/h, pare-chocs reculé de 31 cm et tôle creusée à 45 cm à 50 km/h (GTA seul : 8–11 cm), pare-brise et capot à 50 km/h, rien à 15 km/h, déformation stable. Coût : médiane 0,09 ms, p95 0,66–0,91 ms (phase des bosses), max 2,4 ms | 6/7 ; H9.6 réfutée sur le p95 (cible 0,6 ms) | `201549_softbody_choc` |

### Observé une seule fois, à confirmer

- Le modèle `prop_container_01a` n'est pas intersecté avec le masque 2|16 (véhicules + objets) mais l'est avec 511 (premier essai E2).
- Les handles ont la forme (index << 8) | octet bas 2 à 4. Les index d'une même rafale ne sont pas toujours consécutifs, ce qui suggère d'autres allocations concurrentes.
- Avec `OutputArgument` de SHVDN (mémoire non initialisée), les deux premières images après l'apparition d'une entité ont donné « prêt + impact » avec des coordonnées aberrantes. Cela s'explique par les champs non écrits ; les sentinelles ont remplacé cette lecture.

### Résultats hors jeu (rappel, non revalidés ici)

Noyau optique certifié (108 392 cas à deux interfaces), coût apparié +2,80 ms pour 4 096 rayons sur douze couches, modèle SoftBody, fragments GEN8 et révision du mod LiDAR V du 3 décembre. Voir `../recherche-2026-11-29/`.

### Hypothèses restant à vérifier

| Question | État et prochain test |
|---|---|
| Pourquoi une place sur 10 est restée occupée pendant la première heure, puis libérée après le remplacement de LiDAR V et son autotest | Consommateur inconnu : l'ancien LiDAR V était inactif et n'émet de requête asynchrone que dans son benchmark. Au prochain démarrage, mesurer `admission rafale64` immédiatement, puis après chaque changement (autotest seul, rechargement seul) |
| Débit compté de la révision LiDAR V inférieur à l'historique (médiane 0,77×, mêmes IPS médianes de 25) | La révision écarte les tirs hors fenêtre que l'ancienne version comptait (67 190 → 0 hors jeu). Rejouer les deux versions dans la même session et sur la même scène pour séparer cet effet de celui de la scène |
| Gain d'impulsion pour les images > 33 ms (trois sous-pas ?) | `impulsion_fps` sous forte charge |
| Le focus de streaming (`SET_FOCUS_POS_AND_VEL`) déplace-t-il la collision ? | Non tranché : la collision reste résidente après le départ (hystérésis). Refaire à froid avec un site jamais visité |
| Rayon de collision en ville | Non tranché : contrôle de vérité sans impact même sur place, avec un joueur placé à 300 m d'altitude. Refaire avec le joueur au sol |
| La collision suit-elle la pose d'os ? | Non tranché : les rayons verticaux touchent toujours z = 13,919 m, apparemment le bas de caisse. Refaire avec des rayons visant le dessus du capot |
| LOD et streaming des fixtures GEN8 originales | Non exécuté : il faut enregistrer les YFT/YTYP comme add-on |

## Résultats du 13 décembre 2026 : chocs à très haute vitesse

Pourquoi un simple frôlement arrête-t-il net la voiture au-delà de 300 km/h ? Tableau complet et preuves : [README anglais](README.md#high-speed-contacts-december-13-2026).

- **Le moteur seul reste physique** : sans joueur au volant, de 292 à 519 km/h, la voiture garde 86 à 91 % de sa vitesse le long du mur après 20 ticks (5 essais sur 5).
- **L'arrêt vient de la réparation automatique de Menyoo** : la native `SET_VEHICLE_FIXED` met la vitesse à exactement zéro (9 essais sur 9).
- **Joueur au volant, la voiture heurtée compte double** dans les chocs arrière. Sans joueur, la quantité de mouvement est conservée à 1 à 3 % près vers 295 km/h. L'origine de cet écart reste ouverte : il faut rejouer les essais sans Menyoo ni GameplayFixesV.
- Les essais ratés sont publiés avec leur note d'invalidité dans `results/_echecs_et_premiers_essais/`.

## Conséquences pour LiDAR V et le couplage hybride

1. **La voie asynchrone est inutilisable pour un LiDAR** : 10 rayons par image au plus (parfois 9), soit environ 260 à 600 rayons/s, avec obligation de lire à l'image suivante. La voie synchrone est la seule viable. Le benchmark historique, qui comptait le statut 0 comme « prêt », mêlait des requêtes détruites aux résultats, ce qui confirme le soupçon hors jeu.
2. **Ne jamais laisser de requête asynchrone en vol pendant un lot synchrone** : une fois la réserve pleine, les sondes synchrones sont refusées en silence (handle 0). `lc_cast_sync` marque ce cas en statut 0, et la révision du 3 décembre rejette les lots incomplets.
3. **Pas de compensation de mouvement à prévoir pour les cibles** : la géométrie interrogée correspond à la pose lue par le script au même tick.
4. **Tout lecteur de résultats doit réinitialiser ses tampons** : un raté n'écrit que le drapeau. `LidarCore.cpp` le fait déjà (variables locales remises à zéro).
5. **La portée utile sur la géométrie statique est bornée par le streaming (400 à 700 m)**. Au-delà, l'absence de retour doit être modélisée comme une perte de données et non comme de l'espace libre.
6. **Le port d'impulsion du solveur hybride doit compenser la durée d'image** (×2 si dt ≤ 1/60 s). Les unités sont désormais calibrées : J en kg·m/s, m = masse de handling.
