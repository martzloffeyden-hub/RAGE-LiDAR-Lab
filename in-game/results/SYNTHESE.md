# Synthese automatique des essais en jeu

| Essai | Hypothese | Verdict |
|---|---|---|
| `20261205-151853_horloge` | **H0.1** Un tick de script SHVDN correspond exactement a une image RAGE (Game.FrameCount +1 par tick) | CONFIRMEE |
| `20261205-151923_admission` | **H1.1** Le moteur admet au plus 10 requetes asynchrones dans une meme image (rafales de 64 et 256) | REFUTEE |
| `20261205-151923_admission` | **H1.2** La limite est une reserve de requetes en vol (liberee a la lecture), pas un quota par image | NON TRANCHEE |
| `20261205-151923_admission` | **H1.3** Une requete asynchrone non lue pendant une image est detruite (statut 0 a la premiere lecture a l'age >= 2) | CONFIRMEE |
| `20261205-151923_admission` | **H1.4** Les requetes synchrones restent admises quand la reserve asynchrone est pleine | REFUTEE |
| `20261205-151923_admission` | **H1.5** Une requete asynchrone lue a chaque image est prete a l'age 1 (une image) | CONFIRMEE |
| `20261205-152130_admission` | **H1.2** La limite est une reserve de requetes en vol (liberee par la lecture ou par la destruction apres une image non lue), pas un quota par image | CONFIRMEE |
| `20261205-152130_admission` | **H1.4** Les requetes synchrones restent admises quand la reserve asynchrone est pleine | REFUTEE |
| `20261205-152130_admission` | **H1.6** Une requete synchrone occupe la meme reserve tant qu'elle n'est pas lue (lue aussitot : pas de limite pratique) | CONFIRMEE |
| `20261205-152130_admission` | **H1.5** Une requete asynchrone lue a chaque image est prete a l'age 1 (une image) | CONFIRMEE |
| `20261205-152144_admission` | **H1.2** La limite est une reserve de requetes en vol (liberee par la lecture ou par la destruction apres une image non lue), pas un quota par image | CONFIRMEE |
| `20261205-152144_admission` | **H1.4** Les requetes synchrones restent admises quand la reserve asynchrone est pleine | REFUTEE |
| `20261205-152144_admission` | **H1.6** Une requete synchrone occupe la meme reserve tant qu'elle n'est pas lue (lue aussitot : pas de limite pratique) | CONFIRMEE |
| `20261205-152144_admission` | **H1.5** Une requete asynchrone lue a chaque image est prete a l'age 1 (une image) | CONFIRMEE |
| `20261205-152614_age_pose` | **H2.1** Sonde synchrone emise apres SET_ENTITY_COORDS : elle voit la pose posee dans le meme tick (dt=0) | CONFIRMEE |
| `20261205-152614_age_pose` | **H2.2** Sonde asynchrone emise apres le deplacement : le resultat (lu au tick suivant) correspond a la pose du tick d'emission (dt=0) | CONFIRMEE |
| `20261205-152614_age_pose` | **H2.3** Sonde synchrone emise AVANT le deplacement du tick : elle voit la pose precedente (dt=-1) | CONFIRMEE |
| `20261205-152614_age_pose` | **H2.4** Sonde asynchrone emise AVANT le deplacement du tick : elle est evaluee sur l'etat de fin de tick (dt=0) et non a l'emission (dt=-1) | CONFIRMEE |
| `20261205-152614_age_pose` | **H2.5** Mouvement physique (vitesse) : la sonde synchrone voit la pose lue par le script au meme tick (dt=0) | CONFIRMEE |
| `20261205-152614_age_pose` | **H2.6** Mouvement physique (vitesse) : la sonde asynchrone voit la pose du tick d'emission (dt=0), pas celle du tick de lecture | CONFIRMEE |
| `20261205-153003_impulsion` | **H3.1** Impulsion native (types 1 et 3, scaleByMass faux) : dv = J/m avec m = masse de handling (J en kg.m/s) | REFUTEE |
| `20261205-153003_impulsion` | **H3.2** scaleByMass vrai : dv = valeur passee (m/s), independamment de la masse | CONFIRMEE |
| `20261205-153003_impulsion` | **H3.3** La reponse n'est pas visible dans le tick de l'appel mais entierement au tick suivant | CONFIRMEE |
| `20261205-153003_impulsion` | **H3.4** Des decalages miroirs (+x/-x) produisent des vitesses de lacet opposees et egales ; les simulacres ne bougent pas | REFUTEE |
| `20261205-153003_impulsion` | **H3.5** Une force (types 0 et 2) est integree sur toute la duree de l'image (dv = F*dt_image/m) | REFUTEE |
| `20261205-153003_impulsion` | **H3.6** Une impulsion appliquee a l'origine de l'entite ne cree pas de rotation (origine = centre de masse) | REFUTEE |
| `20261205-153131_impulsion_fps` | **H3.7** Une impulsion native ne transmet que la moitie de J/m quand l'image dure moins de 16,7 ms (un seul sous-pas physique) | REFUTEE |
| `20261205-153254_impulsion_fps` | **H3.8** Correction : doubler J quand GET_FRAME_TIME <= 1/60 s rend dv = J/m quelle que soit la duree d'image | CONFIRMEE |
| `20261205-153325_impulsion_fps` | **H3.7b** Le gain d'impulsion vaut exactement 0,5 si GET_FRAME_TIME du tick <= 1/60 s et 1,0 au-dela | CONFIRMEE |
| `20261205-153325_impulsion_fps` | **H3.7** Une impulsion native ne transmet que la moitie de J/m quand l'image dure moins de 16,7 ms (un seul sous-pas physique) | NON TRANCHEE |
| `20261205-153358_portee_collision` | **H4.1-city** La collision statique n'est disponible que dans un rayon borne autour du joueur (chaud, joueur au centre) | REFUTEE |
| `20261205-153358_portee_collision` | **H4.2-city** Apres teleportation, la collision proche (<=100 m) atteint 90 % en moins de 2 s (echantillons de 15 ticks) | CONFIRMEE |
| `20261205-153358_portee_collision` | **H4.3-city** SET_FOCUS_POS_AND_VEL deplace le centre de streaming de la collision (joueur a l'ecart) | NON TRANCHEE |
| `20261205-153358_portee_collision` | **H4.4-city** GET_GROUND_Z_FOR_3D_COORD reussit exactement la ou un rayon vertical touche (meme collision) | CONFIRMEE |
| `20261205-153358_portee_collision` | **H4.1-desert** La collision statique n'est disponible que dans un rayon borne autour du joueur (chaud, joueur au centre) | REFUTEE |
| `20261205-153358_portee_collision` | **H4.2-desert** Apres teleportation, la collision proche (<=100 m) atteint 90 % en moins de 2 s (echantillons de 15 ticks) | CONFIRMEE |
| `20261205-153358_portee_collision` | **H4.3-desert** SET_FOCUS_POS_AND_VEL deplace le centre de streaming de la collision (joueur a l'ecart) | NON TRANCHEE |
| `20261205-153358_portee_collision` | **H4.4-desert** GET_GROUND_Z_FOR_3D_COORD reussit exactement la ou un rayon vertical touche (meme collision) | CONFIRMEE |
| `20261205-153544_verite_portee` | **H4.5-desert** Aux rayons [700, 1000] m, une geometrie existe sur place mais n'est pas intersectee depuis le centre (collision non chargee a distance) | CONFIRMEE |
| `20261205-153604_verite_portee` | **H4.5-city** Aux rayons [700, 1000] m, une geometrie existe sur place mais n'est pas intersectee depuis le centre (collision non chargee a distance) | NON TRANCHEE |
| `20261205-154510_lidar_autotest` | **H6.1** La revision du 3 decembre se charge en jeu et termine les 18 etapes de l'autotest sans exception | CONFIRMEE |
| `20261205-154510_lidar_autotest` | **H6.2** Chaque etape active de la revision a 100 % de sondes valides (lots synchrones complets) | CONFIRMEE |
| `20261205-154510_lidar_autotest` | **H6.3** Le benchmark asynchrone revise ne compte plus de resultat detruit comme pret : lances = valides, invalides = 0 | CONFIRMEE |
| `20261205-154510_lidar_autotest` | **H6.4** Pas de regression de debit : mediane du rapport tirs/s (revision / 24 novembre) >= 0,8 sur les etapes communes | REFUTEE |
| `20261205-154831_admission` | **H1.5** Une requete asynchrone lue a chaque image est prete a l'age 1 (une image) | CONFIRMEE |
| `20261205-155940_pose_os` | **H5.1** Une pose d'os (PoseMatrix) posee sur un vehicule ne modifie pas son jumeau du meme modele (effet par instance) | CONFIRMEE |
| `20261205-155940_pose_os` | **H5.2** La pose persiste sans etre reappliquee a chaque image (mode 'once') | CONFIRMEE |
| `20261205-155940_pose_os` | **H5.3** Le rendu suit la pose de l'os, uniquement sur le vehicule pose, et revient a l'identique a la remise en etat | CONFIRMEE |
| `20261205-155940_pose_os` | **H5.4** La collision suit la pose de l'os | NON TRANCHEE |
| `20261213-124228_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | REFUTEE |
| `20261213-124228_vitesse_choc` | **H10.2** La perte anormale depend du deplacement par pas (v x dt), pas de la vitesse : le bras ralenti x0,2 la supprime | NON TRANCHEE |
| `20261213-124249_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | CONFIRMEE |
| `20261213-124249_vitesse_choc` | **H10.2** La perte anormale depend du deplacement par pas (v x dt), pas de la vitesse : le bras ralenti x0,2 la supprime | NON TRANCHEE |
| `20261213-124603_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | REFUTEE |
| `20261213-124603_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-124617_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | REFUTEE |
| `20261213-124617_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-124632_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | REFUTEE |
| `20261213-124632_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-124938_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-124946_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125041_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125056_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125106_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125117_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | CONFIRMEE |
| `20261213-125516_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | CONFIRMEE |
| `20261213-125516_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-125600_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | REFUTEE |
| `20261213-125600_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-125855_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125855_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-125905_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125905_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-125914_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-125914_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-130006_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130006_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-130014_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130014_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-130021_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130021_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-130258_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130258_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-130315_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130315_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-130332_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130332_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-130350_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130350_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-130406_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130406_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | CONFIRMEE |
| `20261213-130423_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-130423_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-130612_glissiere` | **H10.9** Une vraie glissiere droite est trouvee automatiquement | REFUTEE |
| `20261213-130725_glissiere` | **H10.9** Sur une vraie glissiere, Elan V supprime l'arret (retention tangentielle a 5 ticks >= 0,85) | CONFIRMEE |
| `20261213-131002_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-131002_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
| `20261213-131011_vitesse_choc` | **H10.1** Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse | NON TRANCHEE |
| `20261213-131011_vitesse_choc` | **H10.4** Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres) | REFUTEE |
