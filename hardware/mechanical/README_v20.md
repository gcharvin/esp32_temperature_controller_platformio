# Boîtier empilable v0.20 — façade de 137 mm et chauffage sur XT60

**137 × 150 × 72 mm** hors pieds, bouton et prises. Les 5 mm supplémentaires sont à droite, vue de face. L'axe de l'encodeur reste à x = 120 mm. Le bouton Ø15 du [kit EC11](https://www.amazon.fr/dp/B0FB97T2YL) laisse 9,5 mm au bord droit. Même un bouton Ø20 laisserait 7 mm. Le trou de bague Ø7,2 est à vérifier sur l'EC11 réel. Le BH1750 reste au-dessus du bouton.

[Assemblage STEP](exports/enclosure_v20_unit.step) · [Deux boîtiers empilés](exports/enclosure_v20_pair.step) · [Vue avant](exports/preview_v20_closed.png) · [Pièces seules](exports/enclosure_v20_printed_parts.step) · [Dossier des pièces à imprimer](exports/parts_v20/)

Le couvercle et le panneau arrière suivent la nouvelle largeur. Les centres des pieds restent à 14 mm des bords, soit x = 14 et 123, y = 14 et 136 mm. Conserver les pieds et le [gabarit de collage](exports/parts_v20/92_Gabarit_pied.stl) de la v0.19. L'empilage est prévu entre deux v0.20. Les logements de droite sont décalés de 5 mm par rapport à la v0.19.

## Renforts de B

Les deux montants libres ont désormais une section de 10 × 8 mm à coins arrondis et un pied de 14 × 12 mm qui se resserre sur 6 mm de haut. Les bossages de 5 × 5 mm, sièges et clips de la v0.19 restent aux mêmes positions au sommet. Les renforts s'arrêtent à z = 36 mm, sous la face inférieure de B à 38,4 mm. Les clips restent interchangeables. La tenue à la flexion et la résistance au déclipsage restent à tester sur une impression.

[Vue des piliers, flanc droit masqué](exports/preview_v20_posts.png) · [Vue ouverte](exports/preview_v20_open.png)

## Dos interchangeable

![Vue arrière](exports/preview_v20_rear.png)

Les centres x et z sont cotés en millimètres depuis le coin inférieur gauche **vu de face**, comme dans l'assemblage. Sur le dos extrait, soustraire 1,8 mm aux hauteurs pour coter depuis son bord inférieur. La plaque de 3 mm d'épaisseur se retire par le haut après débranchement des câbles.

| Fonction et référence | Centre x, z | Découpe v0.20 et origine des cotes |
| --- | --- | --- |
| [USB-C de panneau 30 cm](https://www.amazon.fr/dp/B0G63TVX1D) | 28, 47 | Ø22 demandé pour M21 × 1,5. Enveloppe de bride Ø29, écrou Ø26, réserve intérieure de 31 mm. |
| [Sonde DAOKI PJ-392](https://www.amazon.fr/dp/B08XM6DR96) | 28, 19 | Ø6,3, lamage extérieur Ø14, épaisseur résiduelle 1,5. Reprise de la cote v0.19, à contrôler avec la bague. |
| [Chauffage HUAZIZ XT60BE-F](https://www.amazon.fr/dp/B0CGWLWPSX) | 65, 48 | Passage 19,5 × 12,05, angles R3,8. Deux traversées Ø3,4 pour M3, entraxe 25, centres x = 52,5 et 77,5. |
| [Interrupteur VEXUNGA](https://www.amazon.fr/dp/B0DFPXY7JK) | 109, 47 | 12,6 × 17,6 vertical pour corps estimé 12 × 17 et façade 15 × 21. Poche intérieure 18 × 24, épaisseur de clipsage 1,4. |
| [Alimentation QUARKZMAN DC-099](https://www.amazon.fr/dp/B0GJBKV528) | 109, 20 | Ø11,5 débouchant. Corps supposé M11 d'après le [plan d'un DC-099 comparable](https://www.wnrcn.com/uploadfile/Download/xny.pdf#page=64). La fiche indique un épaulement Ø12,5 et une longueur de 16,5. |

La bride de l'embase XT60BE-F est à l'extérieur. Le dessin HUAZIZ permet de relever le gabarit général de 34 × 15,8 et l'entraxe de 25. Pour le passage central, la CAO part du [plan AMASS XT60E-F](https://pliki.aksotronik.pl/pdf/012682.pdf) de la même famille avec un peu de jeu. Le modèle HUAZIZ peut différer. Essayer l'embase avec son attache de capuchon, ses deux vis et ses écrous avant de retenir la découpe. La CAO représente les volumes de la prise, des bornes et des fixations, sans déformation de la protection souple. Le capuchon doit pouvoir se rabattre sans gêner l'USB-C ni le retrait du dos.

Conserver le [brochage existant de B/J3](../manufacturing/wiring_and_harnesses.md). Le positif du chauffage va à J3.1 et le retour commandé à J3.2. Vérifier les marquages et la continuité hors tension. La fiche de la bascule donne des calibres en courant alternatif et mentionne 12 V. Elle ne confirme pas la coupure de la charge en 24 V continu. Le présent contrôle est mécanique. Les documents de fabrication et les nomenclatures des révisions antérieures restent inchangés.

## Passage des câbles sous B

[Vue des départs de câbles avec B déposée](exports/preview_v20_cables.png) · [STEP des volumes de passage](exports/enclosure_v20_clearance.step) · [Résultats CAO](exports/validation_v20.json)

Les cotes ci-dessous utilisent des hypothèses explicites pour les fiches et les fils. Elles ne constituent pas une mesure des faisceaux reçus.

1. Descendre A et la verrouiller. Raccorder ses fiches XH et la DevKit avant de poser B. Sur A, les connecteurs J1 et J6 commencent 14,5 mm derrière le bord de B, J7 commence 8,5 mm derrière. Ces trois liaisons peuvent donc sortir vers le haut derrière B.
2. Coucher les quatre autres faisceaux dans l'espace entre cartes. Le modèle oriente J2 (LCD, orange) en diagonale vers l'avant droit pour contourner le pilier arrière, J3 (encodeur, bleu) vers l'avant, J4 (TMP117, violet) et J5 (BH1750, vert) vers la droite. La zone libre de 16 × 63 × 48 mm à droite des piliers permet de loger du mou. Éviter de superposer les faisceaux sous B.
3. Le calcul suppose une fiche montée jusqu'à z = 22 mm, 1 mm de sortie droite, un coude de rayon 8 mm à l'axe et un faisceau Ø5 mm. Le haut du faisceau arrive à z = 33,5 mm. La sous-face de B est à z = 38,4 mm. En réservant 3 mm à ses soudures, il reste **1,9 mm**. Vérifier que la somme de la hauteur réelle du connecteur, de la sortie droite, du rayon, du demi-diamètre et de la saillie des soudures reste inférieure à 38,4 mm.
4. **Point critique sur A, avant de monter B**. Brancher J7 et l'USB-C ensemble. Mesurer la longueur rigide dépassant de la prise de la DevKit, gaine rigide comprise. Dans le modèle, J7 commence à 24,35 mm de la face de la prise. La fiche de 22 mm laisse 2,35 mm axialement. Un câble droit Ø4 n'a que 0,43 mm de marge latérale contre J7. La simulation à 27 mm donne un conflit. Si la fiche est trop longue, choisir un surmoulage plus court ou un renvoi coudé dont on vérifiera le sens. Modifier le panneau arrière ne déplace pas ces deux prises sur A.
5. Le connecteur UART J10 est laissé libre sur la version température. Avec le surmoulage USB de 12 mm de large supposé, une fiche XH supplémentaire sur J10 entrerait en conflit. Ce cas et celui du surmoulage de 27 mm sont consignés séparément dans le rapport.
6. Descendre B sans appuyer sur les câbles. Vérifier qu'elle repose d'elle-même sur ses quatre sièges avant de fermer les clips. Installer et raccorder le dos. Les contrôles portent sur les départs sous B, les accès aux borniers, la descente des cartes et le coulissement du panneau équipé sans câbles externes. Le rangement des 300 mm de chaque faisceau, la prise en main et le comportement mécanique en charge restent à valider physiquement.

## Essai et impression

**Commencer par le [gabarit des cinq connecteurs](exports/parts_v20/94_Essai_connecteurs.stl)**, à plat comme fourni. Les découpes, les poches et l'épaisseur reprennent celles du dos, les entraxes entre appareils sont réduits pour économiser la matière. Conserver les deux vis du XT60 au pas de 25 mm. Tester notamment le corps et les ergots du VEXUNGA, la portée du DC-099 avec sa rondelle, la bague du PJ-392, l'écrou du passe-paroi USB-C et la bride HUAZIZ. Le tranchage avec supports activés à un seuil de 10° pour le lamage donne 38 min 51 s et 11,6 g. Sans support, PrusaSlicer signale des ancrages de pont dans le vide.

| Plateau | Durée | Filament |
| --- | ---: | ---: |
| [Coque 01b](exports/parts_v20/01b_Coque_ponts_LCD.stl) | 7 h 05 | 136,94 g |
| [Couvercle, panneau 03b et quatre clips](exports/parts_v20/Couvercle_dos_03b_4_clips.3mf) | 3 h 20 | 72,92 g |
| Total hors essais | 10 h 25 | 209,86 g |

Même profil PrusaSlicer 2.9.4 MK3S DRAFT 0,30 mm et PLA que la v0.19, hors bordure et supports automatiques sur ces deux plateaux. Compter 15 minutes de plus que la v0.19. Le [panneau 03b seul](exports/parts_v20/03b_Dos_membranes.stl) prend 1 h 01. Le [panneau vierge](exports/parts_v20/05_Dos_vierge.step) permet de décliner la connectique.

Retirer les sept voiles de la fenêtre LCD sur 01b et la seule membrane sacrificielle du lamage de sonde sur 03b. Conserver la membrane du BH1750. La coque déclenche une alerte sur les ponts longs. Le plateau groupé signale des extrusions libres et une adhérence faible sur les petits clips. On peut réutiliser les quatre clips de la v0.19 ou les imprimer séparément avec bordure. Les fichiers 3MF ne contiennent pas le profil machine.

## Sources et vérification

Régénération par `uv run --script hardware/mechanical/build_enclosure_v20.py`. Le [générateur](build_enclosure_v20.py) réutilise la géométrie et les tests des v0.18 et v0.19. Les volumes des composants sont des enveloppes de montage. Les contacts négatifs attendus des variantes USB longue et UART sont détaillés dans la section `harness_mm` du [rapport](exports/validation_v20.json). Les montages nominaux figurent dans `collisions_mm3`.
