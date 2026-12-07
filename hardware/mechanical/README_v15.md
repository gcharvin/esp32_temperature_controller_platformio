# Boîtier v0.15 — accès par le dessus

La coque de 155 × 100 × 115 mm, couvercle compris, intègre les façades avant et arrière. Le LCD, A et B descendent dans trois paires de rails successives, avec des butées basses et 0,6 mm de jeu nominal dans chaque rainure. Les lèvres des rainures font 3,2 mm d’épaisseur. Des goussets élargissent chaque pied sur le fond, et six nervures relient les rails aux parois. Les deux rails les plus éloignés des flancs rejoignent respectivement la façade avant (LCD) et la paroi arrière (B). Un clip à rampe intégré à un rail de chaque logement retient le PCB du LCD, A et B avec 0,5 mm de jeu vertical nominal. Le clip s’efface à la descente et revient au-dessus du bord du PCB. Pour retirer un module, pousser son clip vers la façade avant et soulever le PCB. La retenue fonctionne couvercle ouvert. Les quatre crochets du couvercle se libèrent par les fenêtres latérales. Les deux autres pièces imprimées sont la fenêtre translucide et la cassette BH1750.

La surface visible du LCD est à 5,9 mm derrière le plan extérieur de la façade. Un retour imprimé de 2,6 mm prolonge l’ouverture de 78 × 27 mm et masque le jeu autour du module. L’écran descend dans ses rails par le dessus et passe à 0,3 mm du retour avec les cotes nominales du modèle. Vérifier la cote du module réel et le jeu après impression.

## Montage

1. Poser les passe-parois, l’encodeur, la fenêtre et la cassette BH1750 dans la coque ouverte.
2. Descendre le LCD puis A dans leurs rails. Raccorder le LCD et brancher la rallonge USB côté DevKit avant de poser B.
3. Présenter B dans ses rails, environ 40 mm au-dessus des butées. Raccorder J2 (24 V) et J3 (chauffage) hors tension en tenant le corps de chaque bornier pendant le serrage. Raccorder la sonde et les liaisons A–B, puis guider les faisceaux vers le volume à gauche de B en descendant la carte. Vérifier ce cheminement avec les fiches et les fils réels.
4. Clipser le couvercle. Pour intervenir sur B, libérer les crochets par les côtés, soulever le couvercle, écarter le clip de B vers la façade avant puis relever B en accompagnant les fils.

La prise de sonde passe de x=108, z=85 mm à x=22, z=55 mm sur la face arrière. À son ancienne position, elle coupait la trajectoire verticale de J7.

## Accès aux borniers et contrôles CAO

La face arrière bloque l’axe des quatre vis J2/J3 quand B repose sur ses butées. En relevant B de 40 mm, une tige de Ø6 × 75 mm et un manche de Ø26 mm passent au-dessus de la paroi arrière pour chacune des vis. B conserve 25 mm d’engagement dans ses rails. Il faut soutenir B à cette hauteur pendant l’intervention et prévoir le mou correspondant sur les faisceaux. Les axes sont modélisés à partir du pas et de l’orientation des empreintes des [borniers Phoenix Contact 1715721](https://www.phoenixcontact.com/gb/products/1715721). L’essai réel devra valider la prise en main, la longueur des faisceaux et la souplesse des clips.

Les volumes balayés par le LCD, A et B sont libres avec leurs clips écartés dans le modèle CAO. Le contrôle vérifie aussi que chaque ergot s’oppose à la remontée du PCB. La pose se fait avec les faisceaux débranchés et la fiche USB interne écartée pour A. Le contrôle porte sur les enveloppes du modèle. La pose et la dépose du BH1750, la flexion des clips, la résistance des rails à une insertion de travers et le cheminement des fils sont à essayer sur prototype.

## Fichiers

- [Assemblage STEP](exports/enclosure_v15_top_access.step)
- [Quatre pièces imprimées dans un STEP](exports/enclosure_v15_printed_parts.step) et [STEP/STL individuels](exports/parts_v15/)
- [Vue ouverte](exports/preview_v15_open.png), [vue des renforts](exports/preview_v15_rail_braces.png), [vue fermée](exports/preview_v15_closed.png) et [position de service](exports/preview_v15_screwdriver.png)
- [Résultats détaillés](exports/validation_v15.json)

Régénération depuis la racine du dépôt avec `uv run --script hardware/mechanical/build_enclosure_v15.py`.
