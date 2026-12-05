# SoftBody V 2.0 - carrosserie deformable facon BeamNG pour GTA V Legacy (mode histoire)

Chaque vehicule (joueur et PNJ) recoit, a son premier choc, une **cage noeuds-poutres** de 63 noeuds massiques et 238 poutres
(zone d'ecrasement avant, cellule habitacle rigide, toit, flancs, zone arriere), avec 144 tetraedres de volume. Un choc devient
un **crash virtuel** : la cage percute l'obstacle a la vitesse equivalente, se replie et garde sa forme. Le resultat est rendu
par trois canaux : les **os** des pieces (pare-chocs, capot, coffre, portes), la **tole** de GTA (bosses creusees en boucle
fermee), et les **casses** (vitres, serrures, charnieres). GTA garde ses collisions ; le mod ne fait aucun degat au joueur.
Il coexiste avec RealCrashV.

- **Ctrl+Alt+S** : activer / couper (couper remet toutes les carrosseries a neuf).
- Reglages : `scripts\SoftBody.ini` (decimales avec un point). `[Cage] Strength = 1.5` = voitures 50 % plus solides,
  `[Cage] Enabled = false` = carrosserie legere v1 (panneaux seuls), `[General] Trace = true` = journal detaille.
- Journal : `scripts\SoftBody.log`.

## Ce qui vient de BeamNG, et ce qui est adapte a GTA

| BeamNG.drive | SoftBody V 2 |
|---|---|
| Vehicule = noeuds massiques + poutres ressort/amortisseur (`beamSpring` ~4,3 MN/m, `beamDamp` ~580) | Cage 3 x 7 x 3, poutres 5 MN/m, masse de handling repartie (bloc moteur a l'avant) |
| Poutre plastique au-dela de `beamDeform`, cassee au-dela de `beamStrength` | Plasticite a effort borne avec ecrouissage (travail plastique exact), plancher de volume par tetraedre |
| Physique a haute frequence | XPBD 240 Hz pendant le crash (6 sous-pas maxi par image) |
| Collision par les noeuds | GTA garde la collision ; un mur virtuel deformable (empreinte sondee) ecrase la cage, son impulsion est bornee par le dv reel du chassis |
| Flexbody : le maillage suit les noeuds | Os des pieces ponderes par les 6 noeuds les plus proches ; tole creusee par `SET_VEHICLE_DAMAGE` jusqu'a la profondeur de la cage |
| Pieces qui se detachent, vitres | Serrure qui lache (porte/capot/coffre qui battent), charniere qui casse (piece detachee), vitres brisees |

Calibrage : loi de Campbell (rien sous ~8 km/h, ~55 cm d'ecrasement a 56 km/h contre un mur rigide, NCAP), intrusion
habitacle 7 a 10 cm a 50-56 km/h. Choc decale, poteau (enroulement), lateral (bande de hauteur de porte), arriere, tonneau
(contact par le toit quand la voiture n'est pas a l'endroit).

## Mesures

Hors jeu (`tests\SoftBodyTests.exe`, 67 controles) : port bit a bit du banc Python (energie, -26,43 mm, rupture), Campbell
15/30/50/80 km/h = 0,05 / 0,17 / 0,50 / 0,86 m, decale 40 % (gauche 0,93 m, droite 0,00), poteau (centre 0,72 m, cote 0,03 m),
cout du crash virtuel 0,36 ms par image.

En jeu (banc RAGE-LiDAR-Lab, protocole `softbody_choc`, Blista contre conteneur fige, 5 decembre 2026) :

| Choc | Cage (ecrasement avant) | Pare-chocs AV (os) | Tole (max lu) | Casses |
|---|---|---|---|---|
| 15 km/h | 1,8 cm | 0,5 cm | 3,9 cm | aucune |
| 30 km/h | 21 cm | 12 cm | jusqu'a 57 cm au pire point | aucune |
| 50 km/h | 41 cm | 31 cm | 45 cm (GTA seul : 8 a 11 cm) | pare-brise, capot |

Cout du mod : mediane ~0,09 ms, p95 0,66 a 0,91 ms pendant la seconde de bosses qui suit un choc, pire image 2,4 ms.

Mesures du banc E8 utiles a tout mod : `SET_VEHICLE_DAMAGE` ne depend que du produit degat x rayon (P), profondeur 0 sous
P ~ 600, 2,75 cm a 2 500, 13 cm a 10 000, 22 cm a 20 000, plafond 27,3 cm ; appels repetes additifs ; reponse 3 fois moindre
sur les flancs et ~15 fois sur le toit ; coupee par `DeformationDamageMultiplier = 0`. Un rayon de 0,5 a 1,8 (avec un degat
<= 3 200) ne deforme quasiment rien.

## Construire, installer, retirer

```powershell
powershell -ExecutionPolicy Bypass -File <softbody-v>\BUILD_AND_TEST.ps1   # zero avertissement + 67 controles
powershell -ExecutionPolicy Bypass -File <softbody-v>\INSTALL.ps1          # GTA ferme ; garde un INI deja regle
powershell -ExecutionPolicy Bypass -File <softbody-v>\ROLLBACK.ps1         # GTA ferme ; retire tout + profils
```

Limites : cage d'un seul gabarit (berline) etire a la boite du modele ; deux-roues, bateaux et aeronefs ignores ; la tole
ne se deforme que vers l'interieur et jusqu'a 27 cm par point ; les bosses se creusent pendant ~1 s apres le choc (budget) ;
le choc arriere voiture contre voiture a 30 km/h (equivalent mur ~13 km/h) reste presque sans trace.
