# Étrier intérieur d'essai pour le XT60BE-F

Cet [étrier imprimable](exports/essai_XT60/Etrier_4.3_2_15.4_jeu0.4.stl) se monte sur le [dos v0.22](README_v22.md) ou sur le [petit gabarit 95](exports/parts_v22/95_Essai_XT60_switch.stl). Aucune reprise de la façade. [Modèle STEP](exports/essai_XT60/Etrier_4.3_2_15.4_jeu0.4.step).

![Face contre le panneau avec deux écrous M3 en gris](exports/Etrier_4.3_2_15.4_jeu0.4.png)

## Ajustement aux mesures du 19 décembre 2026

La gorge s'étend de 4,3 à 6,3 mm depuis la face intérieure du panneau. Les lèvres occupent la plage de 4,5 à 6,1 mm, avec 0,2 mm de jeu axial de chaque côté. Le corps mesure 18,8 mm de large. En comptant une profondeur de 1,7 mm sur chaque flanc, la largeur au fond de la gorge vaut 15,4 mm. L'ouverture de 16,2 mm donne 0,4 mm de jeu latéral par côté et 1,3 mm de prise par lèvre avant impression.

Les deux lèvres de 1,6 mm descendent dans la gorge du connecteur. La traverse se place en haut et les deux logements hexagonaux s'ouvrent contre le panneau. La gorge s'oppose à l'extraction axiale de la prise. Les vis empêchent l'étrier de remonter et assurent le serrage. Conserver les deux vis en service. La tenue en traction du plastique et de la gorge reste à tester.

## Essai à blanc

1. Reprendre le montage du [XT60BE-F HUAZIZ](https://www.amazon.fr/dp/B0CGWLWPSX) utilisé pour mesurer les 4,3 mm, avec la même disposition du capuchon.
2. Imprimer dans l'orientation fournie, logements vers le haut, sans support. Avec le profil MK3S PLA et une buse de 0,4 mm, régler la première couche à 0,2 mm puis les suivantes à 0,1 mm. PrusaSlicer estime 20 min 23 s et 2,02 g.
3. Hors tension, essayer la descente depuis le haut sur le dos déposé, sans vis. Ne pas forcer. Vérifier que les deux lèvres passent sous l'épaulement, que l'étrier porte sur la paroi et qu'il reste à distance des soudures.
4. Retirer l'étrier, placer les deux écrous M3 de 5,5 mm sur plats et 2,5 mm d'épaisseur dans les logements. Redescendre l'ensemble contre la paroi. Engager les deux vis depuis l'extérieur, à 25 mm d'entraxe, en les centrant avant le serrage. Contrôler la longueur des vis et le jeu à l'extraction.

## Adaptation au capuchon

Si la disposition du capuchon change, mesurer à nouveau la distance entre la face intérieure du panneau et le premier bord de gorge. Remplacer la valeur de `--start` ci-dessous par la mesure obtenue. Les deux autres arguments décrivent la largeur axiale et la profondeur par flanc. Une mesure directe de la largeur entre fonds de gorge peut remplacer `--depth 1.7` par `--neck 15.4`. Le générateur utilise l'assemblage STEP v0.22 pour vérifier l'encombrement et ajoute les cotes au nom des fichiers.

```powershell
uv run --script hardware/mechanical/build_xt60_retainer.py --start 4.3 --width 2 --depth 1.7
```
