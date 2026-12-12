# Intégration ESP32, Home Assistant et pymmcore-plus

La recommandation de partir sur PlatformIO avec MQTT Discovery a été révisée dans les [guidelines firmware et interfaces du 11 décembre 2026](firmware-guidelines.md). Le présent plan conserve les détails de protocole, de banc et d’intégration PC.

Statut : **plan proposé, 7 novembre 2026**. Les étapes ci-dessous restent à
implémenter et valider. Aucun client, adaptateur ou service Lab Assistant
exécutable n'est livré par cette documentation.

Le [pupitre Python du dépôt](../../src/pc_control/README.md) et son moteur
pymmcore-plus utilisent déjà une extension série du PID de banc et un
simulateur thermique. Les étapes qui suivent décrivent le contrat v1
commun et l’intégration réseau.

## Composants à développer

Organisation cible, sans imposer une restructuration immédiate du dépôt :

```text
firmware ESP32
  logique métier et protections
  répartiteur de commandes + bail + déduplication
  transport JSON série
  transport JSON MQTT + disponibilité + découverte HA

paquet Python labassistant (nom de travail, à créer)
  protocol          objets de messages, validation et erreurs
  transports        SerialTransport / MqttTransport
  client            identité, requêtes/réponses, bail, cache de mesures
  devices           TemperatureController, puis autres métiers
  pymmcore          adaptateur LabTemperatureDevice
  ha_gateway        traduction des commandes HA vers le client commun
```

Une instance de client possède une seule route de commande active par appareil.
Pas de bascule USB/MQTT automatique après un timeout : l'état d'exécution est
alors incertain. Relire identité/boot/état avant toute reprise. Les callbacks des
transports ne commandent jamais directement les sorties ou des widgets Qt.

## Étape 0 — qualifier le prototype et l'USB alimenté

Suivre [la revue USB](../../hardware/manufacturing/power_and_usb_review.md),
[le protocole d'essai](../../hardware/manufacturing/usb_service_test.md) et
[le plan de banc](../../hardware/review/routing/electronics_bench_plan.md).
Consigner chaque variante de DevKit, pont USB, rallonge/interposeur et montage.
Ne pas connecter le PC à un montage externe non qualifié pour essayer le protocole.

**Acceptation :** absence de rétroalimentation démontrée, énumération et série
stables, comportement à l'extinction/déconnexion documenté ; ou mode USB déclaré
indisponible en fonctionnement et première intégration réalisée uniquement en MQTT.
La validation des interfaces peut commencer sans charge de chauffage.

## Étape 1 — porter le firmware de régulation

Le dépôt possède déjà une séparation [UI/métier](../../src/pkg/README.md) :
`domain_api` et `temperature_domain`. L'étendre avec des opérations métier typées,
un état partagé et un chemin unique de validation pour l'encodeur et les transports.
Ne pas laisser le parseur série écrire directement dans les paramètres.

Travaux requis :

1. PWM0 GPIO25, ENABLE GPIO27 à zéro dès le boot et en défaut ; FAULT_N GPIO33
   interprété selon la configuration ADS réellement retenue.
2. Lecture NTC via ADS1115 0x49 ; référence diviseur 8,45 kΩ, calibrage et
   détection débranchement/court-circuit/mesure périmée. TMP117 0x48 distinct.
3. PID et acquisition capteur à cadence locale bornée ; buffers, LCD, logs et
   reconnect MQTT ne doivent pas bloquer cette cadence.
4. Défauts mémorisés et réarmement explicite ; absence de redémarrage automatique
   du chauffage à la reconnexion. Le profil température proposé coupe à expiration
   du bail ; cette politique doit être mise à l'essai avant toute utilisation.
5. Exposer une télémétrie complète avec validité, âge, boot et état des sorties.

**Acceptation :** essais capteur valide/invalide/absent, reset, interaction écran
et réseau, avec ENABLE et grille mesurés. Qualification thermique/de défaut
distincte avant chauffage réel. Le firmware de diagnostic reste séparé.

## Étape 2 — implémenter le protocole USB puis son client Python

Implémenter [le protocole](protocol-v1.md) dans le répartiteur, sans dépendance
à une GUI. Commencer par `hello`, `get_state`, puis arbitrage et commandes.
Bibliothèque série Python proposée : `pyserial` ; port explicitement choisi,
identité vérifiée par `hello`, jamais par le seul numéro COM.

Le client Python doit fournir des opérations métier telles que `read_state`,
`claim_control`, `set_target`, `enable`, `stop`, `release_control` ; ces noms
sont une API à développer, pas des fonctions existantes. Les attentes sont
bornées et lèvent des exceptions distinctes (transport, défaut, délai, propriété).
Renouveler un bail de 15 s toutes les 5 s par défaut, avec échéances et budget
de requêtes compatibles avec le descripteur ; arrêter l'expérience si le bail
ne peut plus être garanti.

**Acceptation :** simulateur de protocole puis carte au banc ; ligne tronquée,
surdimensionnée, JSON invalide, valeur hors limites, écriture atomique,
doublon, cache plein, mauvais boot, commande expirée, reset pendant une requête,
bail expiré et arrêt prioritaire. Les scénarios doivent vérifier les effets
métier, pas seulement que le parseur accepte un message.

## Étape 3 — ajouter MQTT sans changer le modèle métier

Installer/configurer Mosquitto sur le Pi ou un hôte réseau, avec comptes et droits
par sujets. Ajouter `MqttTransport` au même client Python ; bibliothèque proposée :
Eclipse Paho. Il n'existe pas de réglage MQTT à activer dans les dépôts pymmcore
inspectés : la connexion est apportée par ce client/adaptateur.

L'ESP32 publie état/disponibilité/descripteur et traite les requêtes à travers le
même répartiteur que la série. Les sessions sont non persistantes, les commandes
non retenues et bornées par leur boot/échéance. Une déconnexion n'arrête pas
l'exécution du contrôle local ; le bail et sa politique d'expiration restent actifs.

**Acceptation :** parité des propriétés/erreurs avec USB ; déduplication croisée
USB/MQTT ; concurrence de deux clients ; coupure Wi-Fi, redémarrage broker,
doublons et retard de messages ; aucune ancienne commande réexécutée à la
reconnexion. Mesurer latence et jitter sans en déduire une garantie temps réel.

## Étape 4 — Home Assistant : lecture d'abord, commande ensuite

### Supervision

Ajouter l'intégration MQTT et publier les configurations de découverte sous
`homeassistant/<component>/<object_id>/config`, retenues, avec `unique_id`
stable et `device.identifiers` fondé sur `device_id`. Republier après connexion
et après le message de naissance de HA (`homeassistant/status` = `online`).
Supprimer une ancienne entité en vidant sa configuration retenue.

Entités initiales : température NTC, température ambiante optionnelle, sortie
commandée, consigne effective, activation effective, défaut et propriétaire.
Utiliser le sujet `/state` comme source ; la disponibilité broker ne remplace
pas la fraîcheur des mesures. Le firmware doit invalider une conversion périmée
selon `max_sample_age_ms`, même s'il continue à publier des états. Exemple de
payload Discovery pour un capteur :

```json
{
  "name": "Température échantillon",
  "unique_id": "labassistant_temp-001_temperature",
  "state_topic": "labassistant/v1/temp-001/state",
  "value_template": "{{ value_json['values']['temperature_c'] if value_json['measurement_valid'] else none }}",
  "availability_topic": "labassistant/v1/temp-001/availability",
  "payload_available": "online",
  "payload_not_available": "offline",
  "expire_after": 3,
  "device_class": "temperature",
  "state_class": "measurement",
  "unit_of_measurement": "°C",
  "device": {"identifiers": ["labassistant_temp-001"], "name": "Température 001"}
}
```

Sujet de configuration de cet exemple :
`homeassistant/sensor/labassistant_temp_001_temperature/config`.
Une valeur invalide rend le capteur inconnu ; l'absence d'état frais le rend
indisponible. Vérifier ce rendu sur la version HA installée. L'état MQTT n'étant
pas retenu, un démarrage HA attend la prochaine publication pour obtenir une
mesure nouvelle ; une éventuelle restauration d'historique ne prouve pas sa fraîcheur.

### Commande

Une entité HA `number` ou `switch` publie habituellement un payload simple :
cela ne fournit pas à lui seul les UUID, jetons et échéances du protocole.
Créer une passerelle HA → client Lab Assistant, sur le Pi ou un hôte dédié.
Son interface d'entrée simple reste un contrat distinct à définir avec son
implémentation ; ne pas envoyer ces payloads aux sujets `/request` de l'appareil.

La passerelle prend explicitement le contrôle hors acquisition, renouvelle son
bail tant qu'elle pilote le chauffage, et renvoie l'état réellement confirmé.
Pas de mode optimiste. Si une expérience ou l'encodeur détient le bail, elle
refuse la commande et expose une erreur ; aucune prise de contrôle forcée.
Une commande d'arrêt peut interrompre l'expérience et invalider le bail :
le pilote scientifique doit le détecter. À l'arrêt/crash de la passerelle,
l'expiration du bail désactive le chauffage du profil initial.

**Acceptation :** découverte après redémarrage HA, absence de doublons,
capteur invalide ou périmé visible ; commandes refusées pendant acquisition ;
état affiché conforme à l'appareil ; arrêt prioritaire ; perte de passerelle testée.

### Place d'ESPHome

Le choix initial proposé est le firmware PlatformIO avec MQTT Discovery.
ESPHome reste une alternative : API native pour HA, MQTT et composant externe
pour le contrat scientifique USB/MQTT. Son API native réseau n'est pas une
API USB-série prête à utiliser. Si plusieurs voies d'écriture sont actives,
toutes doivent passer par le même arbitre ; une entité ESPHome ne doit pas
contourner le bail en écrivant directement la sortie.

Le comportement `reboot_timeout` de l'API/MQTT doit être configuré explicitement
pour éviter un redémarrage simplement parce qu'un superviseur est absent.
Le composant et le PID choisi devront être validés à nouveau ; installer ESPHome
ne conserve pas automatiquement les protections du programme Arduino.

## Étape 5 — adapter l'appareil à pymmcore-plus

Dans le dépôt local inspecté, `UniMMCore` est un sous-type de `CMMCorePlus`
qui charge des périphériques Python et les adaptateurs C++ existants. Son API
est expérimentale : épingler les versions validées. Le premier adaptateur
`LabTemperatureDevice` dériverait de `GenericDevice`, sans fonctions de caméra,
positionnement ou séquence matérielle fictives.

| Propriété Micro-Manager proposée | Source / comportement |
| --- | --- |
| `TemperatureC` | `temperature_c`, lecture seule ; erreur si mesure invalide/périmée |
| `AmbientTemperatureC` | `ambient_temperature_c`, optionnelle, lecture seule |
| `SetpointC` | `setpoint_c`, limites du descripteur, écriture confirmée |
| `Enabled` | `enabled`, valeurs MM `0` / `1` converties en booléens JSON |
| `OutputPercent` | Rapport cyclique demandé, lecture seule |
| `Fault`, `ControlOwner`, `BootId` | Chaînes de diagnostic, lecture seule |
| `Connected`, `MeasurementValid` | Booléens présentés sous forme MM `0` / `1` |
| `MeasurementAgeMs` | Âge conservateur incluant âge au départ, transit estimé et temps depuis réception |

Les getters de mesure utilisent un cache validé et des limites d'âge. Aucun NaN
ni ancienne température présentée comme actuelle. Les setters n'annoncent une
réussite qu'après réponse applicative `ok` ; timeout = résultat incertain et
lecture de réconciliation, sans relance automatique de l'action.

`initialize()` ouvre le transport et vérifie identité/profil ; il ne chauffe
pas et ne monopolise pas le contrôle par simple chargement de l'instrument.
`shutdown()` arrête/libère si cet adaptateur possède le bail, puis ferme les
ressources ; si la liaison est perdue, l'appareil coupe à expiration du bail.
Les callbacks mettent à jour un cache protégé ; les mises à jour Qt doivent
passer par des signaux, sans attendre le réseau dans le thread graphique.
Vérifier sur la version épinglée les événements exposés par le proxy du core
(la copie locale expose notamment `core.events.propertyChanged.emit`).

Schéma de lancement, **non exécutable avant création du paquet et du pilote** :

```python
from pymmcore_plus.experimental.unicore import UniMMCore
from pymmcore_gui import create_mmgui
from labassistant.pymmcore import LabTemperatureDevice  # module à développer

core = UniMMCore()
core.loadSystemConfiguration("microscope.cfg")  # configuration réelle à fournir
core.loadPyDevice("LabTemperature", LabTemperatureDevice(transport="usb", port="COM7"))
core.initializeDevice("LabTemperature")
create_mmgui(mmcore=core, mm_config=False)
```

Le constructeur montré est une proposition d'API. Pour MQTT, changer le transport
et fournir broker, identité appareil et informations d'accès hors du code versionné.
Les widgets génériques de propriétés constituent la première interface ; un panneau
de courbes/expérience peut ensuite utiliser le même client. Tester le chargement,
la sauvegarde/relecture de configuration, les événements et le déchargement :
le passage d'un `UniMMCore` à la GUI ne garantit pas à lui seul tous ces parcours.

**Acceptation :** lecture/écriture par le core, coexistence caméra C++ + instrument
Python, erreurs explicites, interface réactive, arrêt/déchargement propres,
reconnexion sans réactivation. Pas de modification requise dans pymmcore-gui
ou widgets avant d'avoir démontré un besoin avec ce prototype.

## Étape 6 — acquisitions et traçabilité

Ajouter une étape de préparation au moteur MDA ou à son orchestrateur : prendre
le bail, envoyer la consigne, activer, attendre une stabilité définie. Exemple
de critère à qualifier : ±0,2 °C pendant 30 s, avec délai maximal de 10 min,
mesures fraîches et absence de défaut. `busy()` ne doit pas rester vrai pendant
des minutes pour simuler cette attente : celle-ci appartient à l'expérience.
Prévoir annulation, perte du bail et arrêt dans un bloc de nettoyage.

Sauvegarder avec les images, ou dans un journal lié au dataset : identité et
version firmware/protocole, révisions configurées, configuration/calibrage,
consigne, mesure, validité, sortie, défaut, boot, séquence, temps appareil,
temps UTC/monotone de réception et incertitude d'association. Ne pas supposer
que toutes les propriétés Python sont automatiquement conservées par chaque
exporteur OME : vérifier un fichier réellement écrit et rouvert.

Pour l'illumination synchronisée, les moteurs rapides ou vannes à timing précis,
ouvrir un chantier séparé : interface électrique de trigger, buffers de séquence,
horloge locale et protocole d'armement. USB sert à préparer ; le signal matériel
fixe l'instant d'action. Le profil température v1 ne promet aucun de ces mécanismes.

**Acceptation :** acquisition interrompue proprement sur défaut/perte de mesure
ou de contrôle ; journal relisible et lié aux images ; mesure de latence réelle ;
aucune dépendance de l'acquisition USB à Home Assistant ou au broker.

## Points d'entrée vérifiés et références

Copies locales inspectées le 7 novembre 2026 (les chemins ci-dessous sont
relatifs au dossier parent `Documents/MATLAB`, pas à ce dépôt) :

- `pymmcore-plus` : HEAD `352570a`, guide `docs/guides/unicore.md`,
  classes dans `src/pymmcore_plus/experimental/unicore/`, moteur dans
  `src/pymmcore_plus/mda/_engine.py`.
- `pymmcore-gui` : HEAD `0680b61`, injection `mmcore` dans
  `src/pymmcore_gui/_app.py:create_mmgui`.
- `pymmcore-widgets` : HEAD `8e211f8`, widgets dans
  `src/pymmcore_widgets/device_properties/`.
- `MicroManager/pymmcoreplus` : scripts et configurations de microscopes utilisant
  `CMMCorePlus` ; pas d'adaptateur MQTT identifié lors de cette analyse.

Sources officielles consultées pour cette proposition :

- [UniMMCore : adaptateurs Python, expérimental](https://pymmcore-plus.github.io/pymmcore-plus/guides/unicore/).
- [Moteur d'acquisition et extensions](https://pymmcore-plus.github.io/pymmcore-plus/guides/mda_engine/).
- [Code pymmcore-gui](https://github.com/pymmcore-plus/pymmcore-gui).
- [Intégration MQTT et découverte Home Assistant](https://www.home-assistant.io/integrations/mqtt/).
- [Capteur MQTT Home Assistant](https://www.home-assistant.io/integrations/sensor.mqtt/).
- [MQTT ESPHome](https://esphome.io/components/mqtt/) et
  [API native ESPHome](https://esphome.io/components/api/).
- [Client MQTT Python Eclipse Paho](https://eclipse.dev/paho/files/paho.mqtt.python/html/client.html).

Les valeurs de timeout, taille, cadence, TTL et stabilisation de ces documents
sont des valeurs proposées à mesurer, pas des performances qualifiées du système.
