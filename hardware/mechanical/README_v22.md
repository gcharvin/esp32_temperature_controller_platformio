# Boîtier v0.22 — dos ajusté au switch et au XT60

Seul le dos change par rapport à la [v0.21](README_v21.md). Pour un boîtier déjà imprimé, remplacer uniquement le [panneau arrière 03b](exports/parts_v22/03b_Dos_membranes.stl). Imprimer à plat, face extérieure sur le plateau, puis enlever la membrane du lamage du jack de sonde. Le [panneau 03 sans membrane](exports/parts_v22/03_Dos_connectique.stl) et son [STEP](exports/parts_v22/03_Dos_connectique.step) sont aussi disponibles.

![Face extérieure, switch à gauche et USB-C à droite](exports/preview_v22_panel.png)

## Ajustements en millimètres

| Découpe | Corps mesuré | Gabarit v0.21 imprimé | CAO v0.21 | CAO v0.22 |
| --- | --- | --- | --- | --- |
| Switch, largeur × hauteur | 11,88 × 18,2 | ≈ 12 × 16,88 | 12,6 × 17,6 | **12,6 × 19,6** |
| XT60, largeur × hauteur | 18,80 × 11,54 | 18,99 × 11,42 | 19,5 × 12,05 | **19,6 × 12,6** |

- **Switch** — la fenêtre s'allonge de 1 mm en haut et en bas. La poche intérieure de 18 × 24 mm laisse toujours 1,4 mm de paroi aux ergots. Si l'impression reproduit l'écart de 0,72 mm mesuré en hauteur, il restera environ 18,88 mm de passage pour le corps de 18,2 mm.
- **XT60** — vu de l'extérieur, le bord rectiligne est à gauche, vers le switch. Les deux coins de droite, vers l'USB-C, gardent le rayon de 3,8 mm. Les vis M3 conservent leurs passages Ø3,4 et leur entraxe de 25 mm. Il reste 1 mm de matière entre chaque perçage et l'ouverture. À écarts d'impression identiques, le passage serait de 19,09 × 11,97 mm.
- **Prises validées** — le 24 V, le jack de sonde et l'USB-C gardent leurs découpes, leurs centres et leurs appuis.

Le [gabarit 95 de 80 × 30 mm](exports/parts_v22/95_Essai_XT60_switch.stl) est une portion du panneau final. Il reprend les deux ouvertures à leur position relative réelle. Pour un essai, utiliser les mêmes réglages et la même orientation que pour le panneau. Vérifier le verrouillage des ergots du switch, l'appui de la bride du XT60 et le passage des deux vis. La CAO ne simule ni la souplesse des ergots ni les variations d'impression.

Avec le profil PLA MK3S DRAFT 0,30 mm de la v0.20, sans supports, PrusaSlicer 2.9.4 estime **18 min 30 s et 5,43 g** pour l'essai 95 et **1 h 01 et 20,11 g** pour le dos 03b.

[Plateau couvercle, dos 03b et clips](exports/parts_v22/Couvercle_dos_03b_4_clips.3mf) · [Gabarit des cinq connecteurs](exports/parts_v22/94_Essai_connecteurs.stl) · [Assemblage STEP](exports/enclosure_v22_unit.step) · [Contrôles CAO](exports/validation_v22.json)

Régénération depuis la racine du dépôt avec `uv run --script hardware/mechanical/build_enclosure_v22.py`.
