# Mission 17 · NodeBeam, une voiture softbody façon BeamNG, mesurable

NodeBeam est un simulateur nœuds-poutres écrit d'après la documentation publique de BeamNG, sans code ni donnée BeamNG. Il fait rouler à **2 kHz**, la fréquence documentée par BeamNG, une traction de 1 051 kg :
- **Structure :** 474 nœuds et 2 588 poutres, avec portières, montants, vitres, bloc moteur sur supports cassables et peaux fermées qui entrent en contact avec les autres voitures.
- **Pneus :** pressurisés, construits avec les valeurs de l'exemple documenté par BeamNG.
- **Liaisons au sol :** double triangulation, barres anti-roulis, direction à crémaillère, boîte 5 rapports, ABS en option.

Trente-sept scénarios reproductibles mesurent les chocs contre un mur, un poteau ou une autre voiture, la suspension, la conduite et l'effet des dégâts sur la conduite. Rapport complet en anglais : [README.md](README.md). Écarts : [GAP_REPORT.md](GAP_REPORT.md).

```powershell
python -B nodebeam/tools/run_all.py
```

En 70 s, cette commande compile sans avertissement, passe 44 contrôles, joue tous les scénarios et vérifie qu'un crash rejoué donne une sortie identique au bit près. Elle écrit ensuite le tableau d'écarts et les figures.

## Ce qu'il faut savoir avant de lire les chiffres

**Aucune capture BeamNG n'a pu être faite** : pas de BeamNG sur la machine, et aucune télémétrie de crash BeamNG publique. La comparaison se fait sur trois niveaux :
1. Le **modèle documenté** par BeamNG, vérifié par tests unitaires.
2. Les **deux seuls chiffres publiés par BeamNG** pour la voiture de référence (Ibishu Covet 1.5 DXi manuelle) : 0-100 km/h en 12,4 s et 190 km/h.
3. Des **références physiques** (loi de Campbell, raideurs de la NHTSA, plages usuelles), que les voitures BeamNG visent mais qui ne sont pas des mesures BeamNG.

Un [kit de capture BeamNG](beamng-capture/) rejoue les mêmes scénarios et alimente le même tableau. Il n'a jamais tourné.

## Résultats principaux

- **Crash au mur rigide.** Écrasement résiduel à moins de 5 % de la loi de Campbell aux huit vitesses :

  | km/h | 15 | 22 | 30 | 50 | 56 | 64 | 72 | 80 |
  |---|---|---|---|---|---|---|---|---|
  | NodeBeam (m) | 0,079 | 0,167 | 0,246 | 0,487 | 0,550 | 0,654 | 0,761 | 0,848 |
  | Campbell (m) | 0,080 | 0,160 | 0,252 | 0,481 | 0,550 | 0,641 | 0,733 | 0,825 |

  - Calage sur 15, 56 et 80 km/h. Seules 22 et 72 km/h ont été simulées à l'aveugle, une fois les paramètres figés : +4 % chacune. Les erreurs à 30, 50 et 64 km/h avaient guidé la refonte de l'avant.
  - À 56 km/h : 35 g en pic, 23,5 g en moyenne sur 68 ms, restitution 0,10. Tout est dans les plages physiques.
  - L'habitacle cède tard : le tablier recule de 5 cm à 56 km/h, de 20 cm à 80 km/h.
- **Poteau à 30 km/h.** L'avant s'enroule autour : 0,54 m au plus profond, 0,10 m en moyenne sur la largeur du pare-chocs.
- **Voiture contre voiture.**
  - Choc frontal 56 + 56 km/h : 0,60 m chacune, contre 0,55 m face à un mur.
  - Contre une voiture de 1 500 kg, les variations de vitesse sont dans le rapport 1,44 (rapport des masses : 1,43).
  - Choc latéral à 50 km/h : 0,34 m dans la portière (plage 0,22 à 0,36).
- **Irréversibilité.** Un second choc à 30 km/h ajoute 14,8 cm aux 24,6 cm du premier.
- **Suspension.** 1,40 Hz et ζ = 0,28. Les butées travaillent lors d'une chute de 0,5 m, sans rien plier.
- **Conduite.**
  - 0-100 km/h en 11,2 s (BeamNG : 12,4 s, −10 %) et 170 km/h en pointe (BeamNG : 190, −10 %).
  - Freinage 100-0 en 45 m avec ABS, 51 m roues bloquées.
  - Échelon de braquage à 80 km/h : réponse en 0,18 s, roulis 6,3°/g.
  - Double changement de voie réussi à 60 km/h, non terminé à 80 km/h.
- **Les dégâts changent la conduite.** Volant bloqué, la voiture intacte dévie de moins de 0,1 mm sur 60 m. Après un trottoir de 20 cm à 60 km/h, elle dérive de 5,7 m. Après un choc décalé à 30 km/h, de 4,8 m.
- **Énergie.** Les pertes comptées égalent la perte mesurée à 1,4 % près dans les 17 chocs, et aucun choc ne crée d'énergie (remontée maximale 0,7 %).

## Écarts principaux

- **Pas de capture BeamNG.** C'est l'écart principal.
- **Avant de la voiture qui percute de côté trop mou :** 0,23 m, pour 0,16 à 0,20 attendus.
- **Aucune pièce ne se détache.** Capot, portières et pare-chocs font partie d'une seule coque.
- **−10 % sur les deux chiffres publiés par BeamNG.** Rapports de boîte et traînée ne sont pas publiés. Ils n'ont pas été ajustés pour tomber juste.
- **Changement de voie à 80 km/h non terminé.** La voiture ne glisse pas ; le pilote simulé peut être en cause.
- **Lois et valeurs choisies par hypothèse, faute de publication BeamNG.** Écrouissage, charge du pneu, topologie des poutres du pneu, seuils de rupture, résistance du toit, barres anti-roulis.

## Prochaines étapes

Détail dans le [rapport d'écarts](GAP_REPORT.md#next-steps) :
1. Capturer BeamNG.
2. Mesurer dans le jeu. Le cœur tourne maintenant comme module natif du mod de crash du labo. Ses essais hors jeu passent ; rien n'est encore mesuré en jeu.
3. Faire des panneaux de vraies pièces : capot, portières et pare-chocs sur charnières et serrures.
4. Comprendre pourquoi l'avant est trop mou dans un choc latéral.
5. Rejouer le changement de voie avec un pilote qui anticipe.
