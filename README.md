# Contrôleurs ESP32 — Lab Assistant

Plateforme d'instruments de laboratoire : carte A commune (ESP32, écran,
encodeur, réseau) et cartes B métier. Premier instrument : régulation thermique.

Lab Assistant est l’interface web des instruments, basée sur Home Assistant
et hébergée sur un Raspberry Pi ou un PC. Le pupitre Python assure l’accès
local aux instruments reliés en série et peut partager leur session avec
pymmcore-plus.

- [Architecture Lab Assistant et état réel du projet](docs/lab-assistant/README.md)
- [Guidelines firmware et interfaces — ESPHome, MQTT, USB et pymmcore-plus](docs/lab-assistant/firmware-guidelines.md)
- [Proposition de protocole commun USB/MQTT](docs/lab-assistant/protocol-v1.md)
- [Intégration Home Assistant et pymmcore-plus](docs/lab-assistant/integration-plan.md)
- [Pupitre Python et moteur d’acquisition thermique](src/pc_control/README.md)
- [Prototype Home Assistant Container et intégration Lab Assistant](lab-assistant/README.md)
- [Cartes, spécifications et limites du prototype](hardware/README.md)
- [Catalogue des futures cartes métier](hardware/CARTES_METIER.md)
- [Organisation du firmware métier/UI](src/pkg/README.md)
- [Firmware séparé de diagnostic, sans chauffage](firmware/diagnostic/README.md)
- [Cible ESPHome NTC sur USB-série, sans chauffage](firmware/esphome/README.md)

L'architecture Lab Assistant proposée le 7 novembre 2026 est complétée par
les guidelines firmware du 11 décembre 2026.
Le firmware principal reste Arduino/PlatformIO. La cible ESPHome de banc
transmet les mesures NTC sur USB. Le pupitre Qt et le moteur thermique
pymmcore-plus utilisent une extension série du PID de banc. Le protocole v1
commun et la passerelle réseau Lab Assistant restent à intégrer.
