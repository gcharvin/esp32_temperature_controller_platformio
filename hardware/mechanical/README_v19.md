# Boîtier empilable v0.19

**132 × 150 × 72 mm**, hors pieds, bouton et prises. Cette version gagne 28 mm en largeur sur la [v0.17](README_v17.md). Elle reprend les cartes superposées de la [v0.18](README_v18.md) avec 18 mm supplémentaires à droite du LCD pour libérer complètement le couvercle.

[Un appareil dans Fusion](exports/enclosure_v19_unit.step) · [Deux appareils empilés](exports/enclosure_v19_pair.step) · [Pièces imprimées seules](exports/enclosure_v19_printed_parts.step) · [STL, STEP et plateaux 3MF](exports/parts_v19/)

![Deux appareils sur pieds adhésifs](exports/preview_v19_pair.png)

## Pieds et logements

La référence retenue pour le modèle est la [butée noire 3M Bumpon SJ5012](https://www.3mfrance.fr/3M/fr_FR/p/dc/v000057350/), cylindrique, en polyuréthane adhésif, avec une surface de contact plate. 3M indique Ø12,7 × 3,6 mm. [Farnell France](https://fr.farnell.com/3m/sj5012/pare-chocs-cylindrique-pu-12-7mm/dp/3577830) la propose par 56 et indique 3,5 mm. La [fiche technique 3M](https://multimedia.3m.com/mws/media/117314O/3m-bumpon-protective-products-molded-shapes-colored-and-clear-series-sj-50-53-54-55-57-61-tds.pdf) donne une tolérance générale de ±0,5 mm. Essayer les pieds du lot réel avant l'impression en série.

- Coller quatre pieds sous le fond plat après impression. Les centres, à 14 mm des deux bords adjacents, sont à x = 14 et 118 mm, y = 14 et 136 mm depuis le coin avant gauche. L'entraxe est de 104 × 122 mm.
- Dans le couvercle, quatre logements de Ø14,5 mm et 1,2 mm de profondeur, avec un chanfrein d'entrée de 0,45 mm, reçoivent les pieds du boîtier supérieur. Il reste 1,8 mm de matière sous chaque cuvette grâce aux renforts intérieurs. Le jeu radial nominal est de 0,9 mm avant les écarts de collage et d'impression.
- Avec des pieds de 3,6 mm non comprimés, il reste 2,4 mm entre coques. Le pas est de 74,4 mm. Deux appareils posés sur la table font 150 mm de haut avec les pieds du premier. Les logements limitent le glissement latéral. Chaque appareil se soulève librement.

[Coupe sur un pied](exports/preview_v19_foot.png) · [Vue de dessus](exports/preview_v19_closed.png)

## Essai avant impression complète

1. Imprimer le [gabarit et une cuvette d'essai](exports/parts_v19/Essai_pied_et_gabarit.3mf). Les deux objets sont déjà orientés. Tester le pied dans la cuvette avant de retirer la protection de l'adhésif. Vérifier le pont au fond de la cuvette et l'entrée du pied dans le gabarit.
2. Sur le boîtier retourné, poser la plaque percée contre le fond avec ses deux rebords en appui sur les flancs extérieurs. Le trou de Ø13,6 mm centre le pied. Retirer la protection, poser le pied sans décaler le gabarit, presser puis soulever le gabarit. Répéter aux trois autres coins sur le fond propre et sec.
3. Vérifier que les quatre pieds portent ensemble, que la boîte ne bascule pas et que le couvercle inférieur ne fléchit pas sous le poids réel. Tester le comportement avec les câbles branchés. Pour ouvrir l'appareil inférieur, soulever d'abord celui du dessus.

## Façade et montage

- Le bouton du PEC11 est à droite de l'écran. Son trou Ø7,2 mm est centré à x = 120 et z = 24 mm depuis le coin inférieur gauche vu de face. Le bouton Ø20 mm dépasse de 17 mm à l'avant.
- Le BH1750 est juste au-dessus, à x = 120 et z = 54 mm. La carte de 23 × 16 mm descend en orientation portrait dans deux guides, cellule vers la façade. Le connecteur et ses soudures restent à vérifier sur le module utilisé. Le couvercle limite la remontée. La fenêtre optique borgne Ø8,4 laisse une peau de 0,6 mm. Vérifier la transmission du filament.
- Poser l'encodeur et le BH1750 avant les cartes. Le couvercle reste indépendant du câblage. Descendre le LCD puis A, raccorder les fiches masquées par B et installer B sur ses quatre appuis avec les clips pivotants. Les positions des PCB, les perçages arrière et le montage optionnel du TMP117 suivent la [v0.18](README_v18.md).
- Le dos coulisse toujours par le haut et affleure les montants. Avec la nouvelle largeur, utiliser le [dos vierge v0.19](exports/parts_v19/05_Dos_vierge.step) pour les variantes. Le dos de la v0.18 est trop étroit.

[Vue ouverte](exports/preview_v19_open.png) · [Vue arrière](exports/preview_v19_rear.png) · [Test des glissières](exports/parts_v19/Essai_glissieres.3mf)

## Impression

Le [gabarit et la cuvette](exports/parts_v19/Essai_pied_et_gabarit.3mf) demandent environ **13 min et 3,57 g**. Le couvercle seul se tranche sans alerte avec les cuvettes côté plateau. Le fond de la grosse coque est entièrement plan.

| Plateau | Durée estimée | Filament |
| --- | ---: | ---: |
| [Coque 01b](exports/parts_v19/01b_Coque_ponts_LCD.stl) | 6 h 55 min | 132,56 g |
| [Couvercle, dos 03b et quatre clips](exports/parts_v19/Couvercle_dos_03b_4_clips.3mf) | 3 h 15 min | 70,90 g |
| Ensemble hors essais | 10 h 10 min | 203,46 g |

PrusaSlicer 2.9.4, MK3S, 0.30mm DRAFT @MK3, buse de 0,4 mm, Generic PLA - acier trempé, mode normal, sans supports automatiques ni bordure. Le même profil donnait 12 h 05 pour la v0.17 et 9 h 15 pour la v0.18. Les 3MF contiennent les pièces sans profil machine.

Les ponts longs restent signalés sur les deux plateaux et l'adhérence des petits clips sur le second. Contrôler les ponts dans l'aperçu du trancheur et ajouter une bordure aux clips si besoin. Retirer les sept voiles de la fenêtre LCD sur 01b et les deux membranes des lamages de 03b. Les pièces 01 et 03 du [dossier individuel](exports/parts_v19/) permettent de choisir ses propres supports.

## Vérifications

Le [rapport CAO](exports/validation_v19.json) couvre les enveloppes d'implantation, la course du dos équipé et des cartes, l'accès aux trois liaisons A–B et au tournevis, les clips, la pose du capteur et de l'encodeur ainsi que l'entrée des quatre pieds dans les cuvettes. Il reste à vérifier sur pièces imprimées les tolérances, la tenue du collage, le câblage, les températures en pile et la rigidité sous charge. Aucun nombre maximal d'appareils superposés n'a été qualifié.

Régénérer depuis la racine du dépôt avec `uv run --script hardware/mechanical/build_enclosure_v19.py`. Le [générateur v0.19](build_enclosure_v19.py) réutilise la géométrie paramétrée de la v0.18.
