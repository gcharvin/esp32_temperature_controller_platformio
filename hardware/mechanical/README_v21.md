# Boîtier v0.21 — aérations alignées

La [coque v0.21](exports/parts_v21/01b_Coque_ponts_LCD.stl) remplace celle de la [v0.20](README_v20.md). Le couvercle, le panneau arrière, les clips, les pieds et le gabarit de connecteurs de la v0.20 restent utilisables. L'encombrement reste de 137 × 150 × 72 mm hors pieds, prises et bouton.

![Aérations du flanc droit](exports/preview_v21_side.png)

Les deux flancs ont chacun deux rangées de dix ouïes de 3,2 × 13 mm. Les axes sont à 14,5 et 48,5 mm du dessous de la coque. Chaque rangée commence à 31,8 mm de l'avant et se termine à 31,8 mm de l'arrière. Le pas est de 9,6 mm et la largeur de matière entre deux fentes est de 6,4 mm.

## Fixation du TMP117

Sur le **flanc gauche vu de face**, utiliser les **4ᵉ et 6ᵉ ouïes du bas en partant de l'écran**. Les vis sont à 60,6 et 79,8 mm de la façade avant et à 11,6 mm du dessous. L'entraxe reste de 19,2 mm. Le support et le renfort de paroi sont décalés ensemble de 2 mm vers l'arrière par rapport à la v0.20.

Réutiliser le [support Adafruit 4821](exports/parts_v17/04_Support_TMP117.stl) avec les deux M2,5 × 8 et les rondelles Ø6 du [montage initial](README_v17.md#support-rapporté-du-tmp117). Installer A puis le support, fiche vers l'arrière, avant de descendre B. Pour déposer le capteur par le haut, retirer B d'abord.

[Vue du support en place](exports/preview_v21_TMP117.png) · [Assemblage STEP](exports/enclosure_v21_unit.step) · [Coque sans voiles LCD](exports/parts_v21/01_Coque.stl) · [Pièces à imprimer](exports/parts_v21/) · [Rapport des contrôles CAO](exports/validation_v21.json)

Régénération depuis la racine du dépôt avec `uv run --script hardware/mechanical/build_enclosure_v21.py`. Le support optionnel est représenté dans la vue de détail. Le STEP principal conserve la configuration sans capteur optionnel de la v0.20.

PrusaSlicer 2.9.4 estime la coque 01b à 7 h 11 et 136,17 g avec le profil MK3S DRAFT 0,30 mm de la v0.20. L’alerte sur les ponts longs subsiste. Les sept voiles de la fenêtre LCD sont à retirer après impression.
