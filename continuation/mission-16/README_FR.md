# Mission 16 · La décompilation de RAGE vaut-elle encore la peine ?

**Décision (6 décembre 2026) : le filon de la décompilation est épuisé pour ce labo.** Le code exécutable de GTA V Legacy 1.0.3889.0 est chiffré sur disque. Il n'existe en clair que dans la mémoire du jeu en cours d'exécution, processus protégé que les règles du labo mettent hors de portée. Tout ce que le labo attend encore du moteur se mesure moins cher au banc en jeu ou se lit dans la couche de données en clair. Le prochain gain mesurable est le réalisme softbody : [Mission 17, NodeBeam](../../nodebeam/README_FR.md).

Rapport complet et tableaux : [README.md](README.md).

## Observé (lecture seule, fichier SHA-256 `677e4e35…802e5`)

- **Code chiffré au repos.** Les deux sections exécutables sont à 7,998 et 7,991 bits/octet, et 9 653 pages de 4 Kio sur 9 888 dépassent 7,8. Cinq témoins MSVC, dont trois livrés dans le même dossier de jeu, sont entre 6,1 et 6,45, sans aucune page au-dessus de 7,8. Le test de cohérence prologue/unwind passe **1 fois sur 90 719** sur GTA5.exe, contre 97 à 99,4 % sur les témoins. Ce seul passage est le point d'entrée PE, ce qui est compatible avec un chargeur en clair. GTA5.exe et les témoins portent tous l'en-tête `Rich` du linker MSVC. [Script](../../rage/static_surface.py) · [Preuve](../../rage/evidence/static-surface.json)
- **Aucune structure statique côté code.** On trouve 30 descripteurs RTTI, aucun de physique, de fragment ou de véhicule. Les missions précédentes ont mesuré 0 littéral d'identifiant natif et 0 référence de code vers 72 chaînes vérifiées.
- **La couche de données est en clair.** `gameconfig.xml` déclare les pools physiques : 18 000 instances physiques, 5 000 fragments, 3 000 roues, 46 700 bounds statiques. Aucun pool ne concerne les requêtes de forme, donc la réserve de 10 mesurée en jeu (E1) est fixée dans le code. `materials.dat` contient 213 matériaux, avec frottement et élasticité RAGE (bitume 1,0 / 0,4). La règle de combinaison au contact se mesure en jeu. [Sonde](../../rage/data_layer_probe.py) · [Preuve](../../rage/evidence/data-layer.json)

## Incertain

Le procédé de déchiffrement n'a pas été étudié, volontairement. On ne sait pas non plus si une image déchiffrée en mémoire se décompilerait proprement : c'est une hypothèse, pas une mesure.

## Coût et rendement

- **Décompiler** imposerait de lire la mémoire du processus protégé. C'est interdit par les règles du labo, et le résultat ne serait pas publiable puisqu'il s'agirait du code de Rockstar. Le coût est donc non borné pour un rendement publiable nul.
- **Les six questions moteur restantes** relèvent toutes du banc en jeu : collision et pose d'os, combinaison des matériaux, emplacement réservé au démarrage, focus de streaming, impulsion au-delà de 33 ms, résolution du plafond de bosse. Cela représente environ une heure de banc, puisque le 5 décembre 15 essais ont tenu en 41 minutes. Chaque réponse affine une correction déjà appliquée, aucune ne change le réalisme d'un choc ou d'une conduite.
