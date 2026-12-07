# Boîtier v0.16 — retours de l’impression v0.15

La v0.16 reprend l’implantation verticale éprouvée pour A et B. Le LCD descend toujours par le dessus. Ses deux guides ont une lèvre arrière et une butée basse. Côté écran, les guides sont évidés pour laisser passer un corps d’afficheur aussi large que son PCB. Le rebord de façade sert d’appui avant et deux butées de 8 mm sous le couvercle limitent la remontée. Les trous du PCB pourront servir de fixations une fois leur diamètre et leur entraxe mesurés.

Les clips de A et B ont un bras de 24 × 7 × 1,8 mm, contre 19 × 4,5 × 1,5 mm pour la partie flexible de la v0.15. Le nez est épaissi. L’effort d’enclenchement et la durée de vie dépendent du matériau et de l’impression. Vérifier plusieurs cycles sur un prototype.

Les ouïes sont verticales, larges de 3,2 mm, hautes de 13 mm et arrondies en tête. Vérifier l’aperçu du trancheur pour les imprimer sans supports.

La CAO vérifie le passage vertical du LCD avec un corps fictif affleurant les deux bords du PCB, en conservant la profondeur et la hauteur de l’enveloppe de référence. Elle vérifie aussi la pose et la retenue de A et B et le passage du tournevis pour J2/J3 à la position de service. Les dimensions du LCD imprimé restent à relever.

- [Assemblage STEP](exports/enclosure_v16_top_access.step)
- [Pièces STEP et STL](exports/parts_v16/)
- [Vue du boîtier](exports/preview_v16_closed.png)
- [Résultats CAO](exports/validation_v16.json)

Régénération depuis la racine du dépôt avec `uv run --script hardware/mechanical/build_enclosure_v15.py --v16`.
