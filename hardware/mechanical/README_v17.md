# Boîtier v0.17 — cartes horizontales

Dimensions de la coque fermée, hors boutons et prises, 160 × 150 × 72 mm (largeur × profondeur × hauteur). La v0.16 mesure 155 × 115 × 100 mm dans le même ordre. Le LCD vertical fixe l’essentiel de la hauteur. A et B sont côte à côte, composants vers le haut, avec 12 mm entre les bords des PCB.

Le LCD conserve le rebord en retrait, ses guides dégagés côté écran et les butées sous le couvercle. Chaque carte horizontale repose sur quatre sièges et se retient par deux clips pivotants sur des axes intégrés à la coque. Imprimer quatre exemplaires du clip, puis les emboîter latéralement sur leurs axes. Faire tourner les clips d’un quart de tour pour libérer la carte. Deux coins en L par PCB limitent le mouvement dans le plan, avec 0,30 mm de jeu latéral nominal et 0,25 mm aux extrémités. Les mâchoires des clips ont des bouts carrés d’environ 1,44 mm de largeur et 2,6 mm d’épaisseur. Leur emboîtement et la tenue en position sont à vérifier sur la pièce imprimée. Les ouïes restent verticales et le couvercle est clipsé. La rallonge USB-C de panneau débouche à l’arrière, avec les prises 24 V, chauffage et sonde. Son corps se place dans le dégagement entre les PCB. Vérifier la longueur et le rayon de courbure de la rallonge jusqu’à la DevKit sur le prototype.

## Clips du couvercle

Les quatre bras font 7 mm de large. Leur partie flexible passe de 1,35 à 1,60 mm d’épaisseur et s’évase progressivement jusqu’à environ 2,9 mm au raccord avec le plateau. Les crochets font 7 mm de large et reprennent les ouvertures de la coque v0.17 déjà imprimée. En CAO, chaque crochet engagé bute sur le bord de son ouverture quand on soulève le couvercle. Un contrôle géométrique avec les bras écartés vérifie le passage vertical. L’effort d’enclenchement et la tenue aux cycles restent à vérifier sur la pièce imprimée.

## Capteur BH1750

Le PCB descend directement dans deux glissières épaisses, solidaires de la façade et prolongées jusqu’au fond pour démarrer sur une base continue à l’impression. Les glissières ont des butées basses et deux plots sous le couvercle limitent la remontée. Un évidement borgne laisse une membrane intégrale de 0,6 mm. Mesurer la réponse du BH1750 derrière le filament choisi, notamment avec une coque sombre ou opaque. Le contrôle CAO couvre le PCB et le boîtier du capteur, avec le connecteur débranché.

L’encodeur repéré dans la nomenclature est le Bourns PEC11-4215F-S24. Les glissières laissent 20,8 mm entre leurs faces intérieures autour de l’axe. L’enveloppe CAO de 16 mm passe avec 2,4 mm de chaque côté, et son approche à l’horizontale depuis l’intérieur a été contrôlée. Le passage de la bague M7 a également été contrôlé. Tenir compte de la largeur réelle des soudures, des gaines et de la tolérance du trou imprimé.

## Support rapporté du TMP117

Le [support à imprimer](exports/parts_v17/04_Support_TMP117.stl) se monte sur la
coque v0.17 existante, par les **7ᵉ et 10ᵉ ouïes de la rangée basse du flanc
gauche**, comptées depuis la façade. Imprimer le support à plat, bossages vers
le haut. La CAO correspond au module **Adafruit 4821** de la nomenclature,
25,4 × 17,78 mm, avec des trous Ø2,5 mm espacés de 20,32 × 12,70 mm.
[Plan Adafruit](https://learn.adafruit.com/adafruit-tmp117-high-accuracy-i2c-temperature-monitor/downloads)

1. Introduire les deux écrous **M2** côté dos du support. Fixer le PCB par ses
   deux trous du bas avec deux **M2 × 8 mm**, composants tournés vers l’intérieur
   du boîtier. L’espace de 7 mm entre le PCB et la paroi laisse passer l’air.
2. Mettre deux écrous **M2,5** dans les logements restants. Présenter le support
   à l’intérieur, PCB vers le haut et axes des vis sur les ouïes indiquées.
   Introduire de l’extérieur deux **M2,5 × 8 mm** avec rondelles **Ø6 mm** et
   serrer légèrement. La coque ne demande aucun perçage.
3. Raccorder le connecteur STEMMA QT tourné vers l’arrière à **A/J4** et ancrer
   le faisceau avec un peu de mou. Pour extraire A par le dessus, débrancher le
   TMP117 et déposer le support par les deux vis extérieures.

La CAO vérifie le passage des vis, les dégagements en position montée, la
réserve pour la fiche et le retrait du support. Contrôler l’ajustement des
écrous et des vis sur la pièce imprimée. Pour une mesure d’ambiance, comparer
avec un thermomètre extérieur après stabilisation du boîtier fermé sous tension.

[Vue de montage](exports/preview_v17_TMP117.png) ·
[Support STEP](exports/parts_v17/04_Support_TMP117.step) ·
Régénération avec `uv run --script hardware/mechanical/build_tmp117_mount.py`.

## Façade arrière et câblage

Les positions sont cotées depuis la gauche **vue de face**, puis depuis le fond extérieur de la coque en hauteur. Les faisceaux de puissance partent vers B et l’USB retourne vers la DevKit sur A.

| Élément | Centre x / z (mm) | Destination et logique de placement |
| --- | --- | --- |
| USB-C | 86,6 / 21 | DevKit sur A. Le corps reste dans le dégagement entre les PCB. |
| Sonde NTC | 89 / 48 | B/J4. Le câble de sonde part vers le bord intérieur de B, éloigné du presse-étoupe chauffage. |
| Marche/arrêt SW1 | 114 / 52 | À proximité de l’entrée 24 V, au-dessus du jack. |
| Entrée 24 V | 114 / 27 | B/J2 via SW1. Les fils suivent le côté puissance de B jusqu’à son bornier avant. |
| Presse-étoupe chauffage | 141 / 28 | B/J3, près de son alignement latéral. |

B a été avancée de 5 mm pour réserver la place derrière son bord arrière et conserver la dépose par le dessus avec l’interrupteur fixé. La CAO vérifie le passage vertical des cartes, la rotation de leurs clips, l’accès aux vis J2/J3 et une réserve locale pour les cosses et la sortie des fils de SW1. Les faisceaux complets, leur mou et leurs rayons de courbure restent à valider au montage.

Le logement de SW1 est prévu pour une mini-bascule au format KCD1-101, comme le [HUAREW B0BD39FPRQ](https://www.amazon.fr/dp/B0BD39FPRQ). L’ouverture verticale fait 13,2 × 19,2 mm et une poche intérieure ramène localement la paroi à 1,4 mm. Ces cotes viennent d’un [plan de la famille KCD1](https://www.ecbazis.hu/pdf/switchkcd1-101.pdf), à confirmer sur le HUAREW réel. Imprimer le [gabarit de clipsage](exports/parts_v17/90_Gabarit_essai_KCD1_101.stl) avant la coque complète. La CAO vérifie les dégagements du corps et des fils à leur sortie.

Le logement est validé mécaniquement en CAO. Le pouvoir de coupure du modèle HUAREW et la section de ses fils restent à confirmer pour le 24 V continu et le courant total du boîtier. Le chauffage nominal de 100 W tire à lui seul environ 4,17 A. Utiliser une bascule et des fils portant une spécification DC adaptée avant de placer le composant en série sur cette alimentation.


Câbler le contact central +24 V du jack vers SW1, puis SW1 vers la borne à vis B/J2.1. Si le jack de panneau a des cosses à souder, utiliser un jack pré-câblé et une jonction adaptée pour garder un montage sans soudure. Le retour PGND du jack va directement à B/J2.2. Les deux fils du chauffage vont à B/J3, et la sonde à B/J4. Ce montage coupe l’arrivée 24 V et le chauffage. Si un PC est branché en USB, la DevKit peut rester alimentée par son VBUS. Voir la [revue électrique USB](../manufacturing/jlcpcb/support/power_and_usb_review.md).

## Montage

1. Poser les passe-parois et le capteur de lumière, puis descendre le LCD par le dessus.
2. Ouvrir les quatre clips, poser A à gauche et B à droite, puis rabattre les clips sur les bords libres des PCB.
3. Brancher les faisceaux depuis le dessus, hors tension, puis reposer le couvercle. Vérifier la longueur des faisceaux avec les cartes à plat avant de les fabriquer.

## Contrôles

La CAO vérifie les trajectoires d’insertion à la verticale avec les clips ouverts, la rotation des clips par pas de 5° et la retenue des PCB en position fermée, les corridors axiaux des six fiches des liaisons A–B et l’accès à J2/J3 par le dessus avec un tournevis de tige Ø6 mm, B en place. Le modèle utilise les enveloppes d’implantation et ne valide ni la place pour les doigts ni les rayons de courbure des faisceaux. Les dimensions réelles du LCD et la tenue des fixations imprimées restent à confirmer.

- [Assemblage STEP](exports/enclosure_v17_flat_layout.step)
- [Pièces STEP et STL](exports/parts_v17/)
- [Vue ouverte](exports/preview_v17_open.png), [vue fermée](exports/preview_v17_closed.png), [façade arrière](exports/preview_v17_rear.png), [positions des clips](exports/preview_v17_clip_positions.png), [accès au tournevis](exports/preview_v17_screwdriver.png)
- [Résultats des contrôles CAO](exports/validation_v17.json)

Régénération depuis la racine du dépôt avec `uv run --script hardware/mechanical/build_enclosure_v17.py`.
