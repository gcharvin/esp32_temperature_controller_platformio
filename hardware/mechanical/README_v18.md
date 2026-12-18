# Boîtier compact v0.18

Prototype CAO de **114 × 150 × 72 mm** (largeur, profondeur, hauteur), hors prises et bouton. La largeur et la surface occupée sur la paillasse diminuent de 28,75 % par rapport à la [v0.17](README_v17.md). La profondeur reste dictée par la carte A de 110 mm, le LCD et ses connecteurs. Le bouton dépasse de 17 mm au-dessus du couvercle.

[Assemblage STEP pour Fusion](exports/enclosure_v18_stacked.step) · [Pièces imprimées en position](exports/enclosure_v18_printed_parts.step) · [Fichiers individuels orientés pour le tranchage](exports/parts_v18/) · [Contrôles géométriques](exports/validation_v18.json)

![Vue de face](exports/preview_v18_closed.png)

## Structure et accès

Le fond de 1,8 mm, les flancs de 2,1 mm et la face avant de 3 mm restent solidaires. Cette continuité maintient l'écartement des rails et l'alignement du LCD. Avec quatre panneaux séparés, les jeux de chaque assemblage s'ajouteraient aux angles et il faudrait un cadre supplémentaire pour raidir la boîte. Je réserverais cette solution à une gamme où les faces latérales changent souvent.

A reste à plat en bas. B, tournée de 90° dans son plan, occupe 90 × 65 mm au-dessus de A. Vue de face, elle déborde de 6 mm à gauche et de 9 mm à droite. Les deux appuis de gauche sont reliés au flanc, les deux piliers de droite partent du fond. Les deux cartes reprennent les mêmes clips pivotants. Les faces supérieures des PCB sont à 8 et 40 mm du plan de pose. Il reste 13,36 mm entre le haut de la fiche USB modélisée sur A et la face inférieure de B, avant prise en compte des soudures. Le composant le plus haut de B culmine à 57 mm.

[Vue ouverte](exports/preview_v18_open.png) · [Vue de côté avec le flanc droit masqué](exports/preview_v18_stack.png) · [Dessous du couvercle](exports/preview_v18_controls.png)

L'afficheur de 98 mm conserve sa fenêtre de 78 × 27 mm. Le couvercle reçoit les deux commandes près du bord avant. Depuis le coin avant gauche, le centre du BH1750 est à x = 32 et y = 26,4 mm. Le trou Ø7,2 mm à x = 85 et y = 29 mm correspond à la bague M7 de l'encodeur **rotatif** PEC11 du dossier. Un curseur linéaire demanderait le plan de sa course et de ses fixations. Le couvercle mesure 2,1 mm avec un renfort local à 3 mm sous l'écrou de l'encodeur.

Le BH1750 regarde vers le haut derrière 0,6 mm de matière. Vérifier la lumière reçue avec le filament choisi, notamment s'il est opaque. Un changement d'orientation peut modifier la mesure même avec un filament identique. Pour un emplacement sous étagère ou si les commandes doivent absolument rester de face, une bande à droite de l'écran reste une alternative qui augmente la largeur.

## Dos interchangeable

![Panneau en cours de retrait](exports/preview_v18_slide.png)

Le [panneau équipé](exports/preview_v18_rear.png) descend par le haut dans deux glissières à 45°. Il repose sur le fond et le couvercle clipsé bloque sa remontée. Sa face extérieure est dans le plan des montants à y = 150 mm en position nominale. Le jeu horizontal vaut 0,35 mm par rive, le jeu en profondeur 0,25 mm côté butée intérieure et le jeu sous le couvercle 0,35 mm. L'affleurement réel dépend des tolérances et de la déformation du panneau.

Pour une autre connectique, partir du [dos vierge STEP](exports/parts_v18/05_Dos_vierge.step). Le fichier individuel est à plat, extérieur contre le plateau. Préserver les biseaux et les zones d'appui. Le panneau fait 102 mm au plus large, 98 mm en face extérieure, 67,75 mm de haut et 3 mm d'épaisseur. Dans l'assemblage, son bord inférieur est à z = 1,8 mm. Les centres des ouvertures ci-dessous sont cotés depuis la gauche **vue de face**, puis depuis le dessous du boîtier.

| Ouverture | x (mm) | z (mm) | Usinage prévu |
| --- | ---: | ---: | --- |
| USB-C de panneau | 23 | 45 | Ø16 |
| Sonde NTC | 23 | 21 | Ø6,3, lamage extérieur Ø14, fond de 1,5 mm |
| Presse-étoupe chauffage | 52 | 45 | Ø12,5 |
| Interrupteur SW1 | 93 | 47 | 13,2 × 19,2, poche intérieure, fond de 1,4 mm |
| Entrée 24 V | 93 | 23 | Ø8,3, lamage extérieur Ø15, fond de 2,4 mm |

## Ordre de montage

1. Poser les quatre clips sur leurs axes et les ouvrir. Descendre le LCD dans ses guides puis A sur ses sièges. Verrouiller A.
2. Si le [support TMP117 de la v0.17](README_v17.md) est utilisé, le monter sur les **3ᵉ et 6ᵉ ouïes basses à gauche** depuis la façade, à y = 58,6 et 77,8 mm. La v0.18 réserve son volume et celui de sa fiche. Seuls ces encombrements et les passages des vis ont été vérifiés ici.
3. Avant de mettre B en place, raccorder les fiches de A qui seront recouvertes, dont la fiche USB de la DevKit. Faire sortir les fils vers l'arrière ou sur le côté. Descendre B et verrouiller ses deux clips. Les trois prises de liaison J1, J6 et J7 de A restent accessibles derrière B.
4. Monter les prises sur le dos hors du boîtier. Descendre le panneau, puis terminer les connexions par le dessus. Pour changer le dos, ouvrir le couvercle et débrancher les faisceaux concernés. La course de retrait a été contrôlée avec les prises en place et les câbles débranchés.
5. Poser l'encodeur sur le couvercle. Glisser le BH1750 depuis l'avant vers l'arrière, cellule côté couvercle, connecteur à l'arrière. Le PCB du LCD ferme l'entrée des guides une fois le couvercle en place. Prévoir assez de mou pour le soulever et débrancher les commandes sans tirer sur les fils.
6. Sur le prototype, vérifier la rotation des clips, les rayons de courbure, le passage des soudures et le dégagement des fils sous B. Contrôler aussi les températures, le comportement Wi-Fi de la DevKit sous B et la lecture du capteur après fermeture. Les modèles des composants restent des enveloppes d'implantation.

## Impression et comparaison

**Commencer par le [test des glissières](exports/parts_v18/Essai_glissieres.3mf)**. La paire reprend la largeur réelle, les deux angles, le bas des rails et le profil du dos. Contrôler que le panneau descend jusqu'au fond sans forcer, que le côté plat affleure les montants et qu'il ne bascule pas quand on appuie au centre. Un bourrelet de première couche peut gêner les arêtes basses. L'essai de 33 min 34 s et 9,38 g ne teste pas le voile sur toute la hauteur du panneau.

Les deux plateaux de la version compacte sont les suivants.

1. [Coque 01b](exports/parts_v18/01b_Coque_ponts_LCD.stl), fond sur le plateau. Sept voiles de 0,6 mm soutiennent le haut de l'ouverture LCD tous les 9,75 mm. Les découper et ébavurer les deux bords avant de présenter l'écran. Le rebord inférieur possède une pente à 45°. La [coque 01 sans voiles](exports/parts_v18/01_Coque.stl) permet de choisir ses propres supports.
2. [Couvercle, panneau 03b et quatre clips](exports/parts_v18/Couvercle_dos_03b_4_clips.3mf), encombrement de 228 × 150 mm. Les faces extérieures sont déjà posées à plat. Dégager les deux membranes sacrificielles de 0,3 mm dans les perçages ronds du jack et de la sonde en suivant les trous depuis l'intérieur. **Conserver la membrane du BH1750** sur le couvercle. Pour éviter la découpe des deux membranes, utiliser le [dos 03 percé](exports/parts_v18/03_Dos_connectique.stl) avec supports locaux dans les lamages.

Les fichiers 3MF contiennent les géométries, sans profil machine. Les quatre clips de la v0.17 peuvent être réemployés. Les pièces numérotées 01 et 01b sont des alternatives, de même que 03, 03b et le dos vierge 05. Les STEP de l'assemblage représentent les pièces finies après ébavurage.

### Estimations de PrusaSlicer 2.9.4

Profil local Original Prusa i3 MK3S & MK3S+, buse 0,4 mm, 0.30mm DRAFT @MK3, Generic PLA - acier trempé, mode normal, deux périmètres, remplissage 15 %, sans supports automatiques ni bordure. Même profil et deux plateaux par version. Le support optionnel du TMP117 et le gabarit d'essai sont exclus des totaux.

| Version | Coque | Couvercle et quatre clips, avec dos séparé en v0.18 | Total | Filament |
| --- | ---: | ---: | ---: | ---: |
| v0.17 | 9 h 00 min 52 s | 3 h 04 min 19 s | 12 h 05 min 11 s | 247,97 g |
| v0.18, 01b et 03b | 6 h 23 min 10 s | 2 h 51 min 56 s | 9 h 15 min 06 s | 184,66 g |

Le gain estimé est de **2 h 50 min et 63 g** par boîtier complet. Le [dos 03b seul](exports/parts_v18/03b_Dos_membranes.stl) prend environ 52 min et 16,84 g. Ces estimations n'incluent ni l'ébavurage ni les essais. L'écart avec le temps observé sur la machine peut dépendre du profil et des pièces imprimées ensemble.

PrusaSlicer signale encore des ponts longs sur les deux plateaux et une faible adhérence des petites pièces sur le second. Le parcours de la coque confirme la présence des sept voiles juste sous le pont. Vérifier l'aperçu couche par couche, en particulier les lamages et les lèvres de la fenêtre. Si les clips se décollent, les imprimer séparément avec une bordure. La résistance des piliers et du fond aminci, les efforts d'insertion et la tenue des clips restent à vérifier sur pièces imprimées.

## Régénération

Depuis la racine du dépôt, exécuter `uv run --script hardware/mechanical/build_enclosure_v18.py`. Le générateur réutilise les guides, fixations et enveloppes des révisions antérieures. Les paramètres du panneau, des cartes et des commandes sont regroupés dans [le script](build_enclosure_v18.py). Les contrôles portent sur les volumes modélisés, la course verticale des pièces, les clips par pas de 5°, les six fiches des liaisons A–B et les quatre accès de tournevis. Les faisceaux complets, la place pour les doigts et les essais thermiques n'en font pas partie.
