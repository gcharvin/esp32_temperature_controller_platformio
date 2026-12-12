# Architecture Lab Assistant

Statut : **proposition v0.1, 7 novembre 2026**. Première cible : A 0.4.1 et
B température 0.5.1. Ce dossier formalise la direction du projet ; il ne modifie
ni les cartes, ni les firmwares, ni une installation Home Assistant.

## Intention

Lab Assistant est l’interface web du laboratoire, basée sur Home Assistant.
Elle est hébergée sur un Raspberry Pi ou un PC. Les opérateurs y accèdent
depuis leur navigateur pour consulter l’inventaire, superviser les mesures,
piloter les instruments et gérer les automatisations.

Le poste microscope exécute les acquisitions avec pymmcore-plus. Pour un
instrument Wi-Fi, il interroge l’API de Lab Assistant, qui relaie l’état et
les commandes vers l’instrument. Pour un instrument raccordé en USB ou
RS-232, il utilise la session Python locale que peut partager le pupitre Qt.

## Répartition des responsabilités

| Élément | Responsabilité | Ne doit pas en dépendre |
| --- | --- | --- |
| ESP32 sur A | Boucle de contrôle, validation des commandes, arbitrage, mesures horodatées, interface locale, mise en défaut | Disponibilité du PC, de HA ou du broker |
| Carte B métier | Capteurs, conversion d'énergie, drivers et protections propres à la charge | Transport USB ou Wi-Fi choisi |
| Raspberry Pi ou PC | Hébergement de Lab Assistant | Exécution du PID |
| Lab Assistant (Home Assistant) | Interface web, inventaire, supervision et API réseau pour les instruments | Synchronisation caméra/actionneur |
| Broker Mosquitto optionnel | Distribution MQTT, authentification et droits par sujet | Exécution du PID |
| Client Python du poste | Modèle métier commun, route série directe ou API réseau, fraîcheur et journal d’expérience | GUI particulière |
| Adaptateur UniMMCore | Exposition de l'instrument en propriétés et événements Micro-Manager | Présence d'une intégration HA |
| pymmcore-gui / widgets / moteur MDA | Interaction scientifique et déroulement de l'acquisition | Acheminement des commandes par HA |

```mermaid
flowchart LR
    Web["Navigateur"] <-->|Interface web| HA["Lab Assistant · Home Assistant<br/>Raspberry Pi ou PC"]
    MM["pymmcore-plus · poste microscope"] <-->|API réseau| HA
    HA <-->|Intégration instrument| Wifi["Instrument Wi-Fi"]
    MM <--> PY["Session Python locale"]
    Qt["Pupitre Qt"] <--> PY
    PY <-->|USB / RS-232| USB["Instrument filaire"]
```

L’API à développer pour pymmcore-plus doit fournir les mesures avec leur
fraîcheur et confirmer les commandes appliquées par l’instrument.
Lab Assistant peut utiliser l’intégration ESPHome ou, selon le profil
de l’instrument, un broker MQTT sur le réseau du laboratoire.

## Décisions proposées

1. Un seul modèle métier et un seul répartiteur de commandes dans l'ESP32,
   alimentés par USB, MQTT et l'encodeur. Les transports ne possèdent pas leur
   propre état de régulation.
2. USB-série et MQTT portent les mêmes messages JSON. Ils peuvent être actifs
   simultanément pour la lecture ; les écritures passent par un bail exclusif
   commun aux deux transports. Le détail est dans le [protocole](protocol-v1.md).
3. Régulation et protections exécutées localement. Pour le premier profil
   température proposé : démarrage désactivé, perte/invalidité de mesure →
   chauffage coupé et défaut mémorisé ; perte du bail de contrôle → chauffage
   coupé. Un fonctionnement autonome continu demanderait un profil explicite
   distinct, validé pour l'instrument.
4. Pendant une acquisition Wi-Fi, Lab Assistant relaie les consignes
   de la session d’acquisition. Les changements manuels depuis le tableau
   de bord ou l’encodeur sont refusés pendant cette session. L’arrêt local
   reste prioritaire.
5. Le client scientifique fonctionne en série directe sans réseau. Les
   acquisitions Wi-Fi passent par l’API de Lab Assistant. Les données
   scientifiques sont sauvegardées avec l’expérience.
6. Première implémentation recommandée : poursuivre le firmware PlatformIO
   existant, puis exposer MQTT Discovery à HA. ESPHome reste une voie possible,
   via un composant qui implémente le même contrat et les mêmes protections.

## État constaté et écarts

| Sujet | Disponible dans le dépôt | Reste à faire |
| --- | --- | --- |
| A/B | PCB natifs routés, contrat alimentation et signaux | Qualification physique et thermique ; ne pas confondre dossier préparé et matériel qualifié |
| USB-C | Pont USB/UART de la DevKit, rallonge latérale | Qualification USB + alimentation externe par variante |
| Firmware principal | PID historique, menu, série texte à 9 600 bauds | GPIO25/ENABLE27, ADS1115 0x49, calibrage NTC et protections adaptées |
| Diagnostic séparé | Mesures, page Wi-Fi locale, console ; ENABLE toujours bas | Ne remplace pas le firmware de régulation |
| Lab Assistant | Cette proposition | Protocole, MQTT, client Python, passerelle HA, adaptateur UniMMCore |
| ESPHome | [Cible de banc NTC sur USB-série](../../firmware/esphome/README.md) | Validation physique, régulation et intégration Home Assistant |

Le firmware historique utilise encore le PWM GPIO5 et la lecture analogique
GPIO15, et non la nouvelle chaîne ADS1115. Sa structure UI/métier est un point
de départ, pas une validation de la nouvelle électronique.

## Contraintes matérielles qui restent prioritaires

- A reçoit uniquement du **5 V régulé** ; le 12/24 V est traité sur chaque B.
- **Pas de câble USB ordinaire avec le 5 V externe** tant que VIN/VBUS n'est
  pas qualifié. JP1 n'est pas un multiplexeur de sources. Une coupure VBUS
  dans la rallonge n'est une solution qu'après essais d'énumération, alimentation
  du pont, extinction et absence de retour de courant.
- L'USB partage une masse avec le PC ; il ne fournit pas d'isolation galvanique.
- ENABLE participe à l'autorisation, mais B température ne comporte pas de
  coupure thermique indépendante. FAULT_N est issu d'ALERT/RDY de l'ADS1115,
  pas d'un thermostat matériel autonome. La sortie PWM ne mesure ni courant
  ni puissance réellement délivrée.
- I²C et CTRL A/B sont des liaisons internes courtes à 3,3 V, raccordées hors
  tension. Aucun connecteur externe de déclenchement caméra n'est qualifié.

Références locales : [matériel](../../hardware/README.md),
[contrat A/B](../../hardware/interface_ab.json),
[USB/alimentation](../../hardware/manufacturing/power_and_usb_review.md),
[compatibilité DevKit](../../hardware/devkit_compatibility.md),
[plan de banc](../../hardware/review/routing/electronics_bench_plan.md),
[diagnostic](../../firmware/diagnostic/README.md),
[configuration historique](../../src/config/app_config.h).

## Temporalité

| Besoin | Stratégie |
| --- | --- |
| Température, ambiance, états, changements de consigne | MQTT ou USB ; attendre un état confirmé et frais |
| Démarrer une acquisition après stabilisation | Contrôle logiciel avec tolérance, durée de stabilité et délai maximal explicites |
| Associer une mesure à une image | Conserver horodatage appareil, horodatage réception, âge et incertitude d'alignement |
| Action à chaque exposition / précision sous la milliseconde | Séquence locale préchargée et déclenchement matériel ; carte/firmware dédiés à concevoir |

L'USB réduit certaines sources de variabilité mais ne garantit pas le temps
réel : système hôte, buffers UART et ordonnancement introduisent des délais.
MQTT n'a pas de borne de latence garantie. Une propriété « séquençable » dans
Micro-Manager ne doit être annoncée que si l'appareil exécute réellement les
séquences ; le profil température initial n'en annonce aucune.

## Documentation d'implémentation

- [Guidelines firmware et interfaces](firmware-guidelines.md) — orientation du 11 décembre 2026, qui révise la recommandation MQTT/PlatformIO ci-dessus.
- [Protocole v1 proposé](protocol-v1.md) : messages, transports, arbitrage et défauts.
- [Plan d'intégration](integration-plan.md) : composants, ordre de réalisation,
  critères d'acceptation, sources et points d'entrée locaux.
