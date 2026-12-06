# Mission 17 · NodeBeam, une voiture softbody façon BeamNG, mesurable

NodeBeam est un simulateur nœuds-poutres écrit d'après la documentation publique de BeamNG, sans code ni donnée BeamNG. Il fait rouler à **2 kHz**, la fréquence documentée par BeamNG, une traction de 1 051 kg :
- **Structure :** 354 nœuds et 1 746 poutres.
- **Pneus :** pressurisés, construits avec les valeurs de l'exemple documenté par BeamNG.
- **Liaisons au sol :** double triangulation, direction à crémaillère, boîte 5 rapports.

Vingt et un scénarios reproductibles mesurent le crash, la suspension, la conduite et l'effet des dégâts sur la conduite. Rapport complet en anglais : [README.md](README.md). Écarts : [GAP_REPORT.md](GAP_REPORT.md).

```powershell
python -B nodebeam/tools/run_all.py
```

En 70 s, cette commande compile sans avertissement, passe 29 contrôles, joue tous les scénarios et vérifie qu'un crash rejoué donne une sortie identique au bit près. Elle écrit ensuite le tableau d'écarts et les figures.

## Ce qu'il faut savoir avant de lire les chiffres

**Aucune capture BeamNG n'a pu être faite** : pas de BeamNG sur la machine, et aucune télémétrie de crash BeamNG publique. La comparaison se fait sur trois niveaux :
1. Le **modèle documenté** par BeamNG, vérifié par tests unitaires.
2. Les **deux seuls chiffres publiés par BeamNG** pour la voiture de référence (Ibishu Covet 1.5 DXi manuelle) : 0-100 km/h en 12,4 s et 190 km/h.
3. Des **références physiques**, que les voitures BeamNG visent mais qui ne sont pas des mesures BeamNG.

Un [kit de capture BeamNG](beamng-capture/) rejoue les mêmes scénarios et alimente le même tableau. Il n'a jamais tourné.

## Résultats principaux

- **Crash au mur rigide.**
  - Écrasement résiduel de 0,076 / 0,337 / 0,505 / 0,565 / 0,643 / 0,773 m à 15 / 30 / 50 / 56 / 64 / 80 km/h. La loi de Campbell donne 0,080 / 0,252 / 0,481 / 0,550 / 0,641 / 0,825 m.
  - Calage sur 15, 56 et 80 km/h. Sur les points non vus : +34 % à 30 km/h (hors bande), +5 % à 50 km/h, +0 % à 64 km/h.
  - À 56 km/h, impulsion de 43 g en pic et 23,8 g en moyenne sur 67 ms, restitution 0,16 : tout est dans les plages physiques.
- **Irréversibilité.** Un second choc à 30 km/h ajoute 6,8 cm aux 33,9 cm du premier. 69 % de l'énergie perdue part en déformation plastique.
- **Suspension.** 1,42 Hz et ζ = 0,39. Les butées travaillent lors d'une chute de 0,5 m.
- **Conduite.**
  - 0-100 km/h en 10,6 s (BeamNG : 12,4 s, −14 %) et 157 km/h en pointe (BeamNG : 190, −17 %).
  - Freinage 100-0 en 39,8 m.
  - Échelon de braquage à 80 km/h : temps de réponse 0,42 s, trop lent par rapport aux 0,15 à 0,35 s d'une voiture réelle. Roulis 8,1°/g.
  - Double changement de voie réussi à 60 km/h, raté à 80 km/h.
- **Les dégâts changent la conduite.** Volant bloqué, la voiture intacte dérive de 0,3 mm sur 60 m. Après un choc décalé à 30 km/h, elle dérive de 19,5 m (pincement de +8,1°). Après un trottoir de 20 cm à 60 km/h, de 0,43 m.

## Écarts principaux

- **Pas de capture BeamNG.** C'est l'écart principal.
- **Caisse grossière.**
  - Aucune intrusion d'habitacle.
  - Le poteau écrase l'avant à plat sans l'enrouler : affirmation vérifiée dans le replay 3D, puis retirée.
  - Trop d'écrasement à 30 km/h.
- **Pneu.**
  - Pas de perte d'adhérence en glissement, car l'exemple BeamNG a des coefficients statique et dynamique égaux.
  - Résistance au roulement qui croît avec la vitesse.
- **Réponse en lacet lente, sans barre anti-roulis.**
- **Quatre lois choisies par hypothèse, faute de publication BeamNG.**
  - Écrouissage.
  - Charge du pneu.
  - Amortissement implicite.
  - Topologie des poutres du pneu.

## Deux semaines de plus

Détail dans le [rapport d'écarts](GAP_REPORT.md#next-two-weeks) :
1. Capturer BeamNG.
2. Raffiner la caisse.
3. Modéliser le glissement des pneus.
4. Porter le cœur dans SoftBody V en jeu et le mesurer au banc.
5. Ajouter une barre anti-roulis.
