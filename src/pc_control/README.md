# Pupitre Python des instruments

Depuis la racine du dépôt sous PowerShell, avec `uv` et Python 3.12.

```powershell
uv run --no-project --python 3.12 --with-editable './src/pc_control[gui]' lab-instruments --demo
```

Sans `--demo`, **Connexion série…** ouvre la liste des ports et des
profils de firmware. Les réglages proposés pour le PID de banc sont
115200 bauds et 8N1. **Tester la communication** attend une trame
reconnue et, pour le PID de banc, essaie aussi une requête d’état.
**Ajouter** conserve la connexion pour le pupitre. Plusieurs instruments
peuvent être ouverts sur des ports différents. La liaison RS-232 passe
par un adaptateur série adapté à l’électronique de l’instrument.

Sur le profil PID de banc, le pupitre envoie l’heure du PC dès la
connexion, puis la resynchronise pendant la lecture. L’écran du contrôleur
affiche **USB / PC** pendant la session et affiche l’heure en hh:mm.
Le réglage **Display → LCD backlight** éteint ou rallume le rétroéclairage
et mémorise le choix sur le contrôleur.

| Profil | Mesure | Réglages |
| --- | --- | --- |
| PID de banc avec l’extension PC | NTC, consigne effective, PWM demandé, état PID, température ambiante si disponible | Consigne, gains, R25, limite haute, autorisation de chauffe, début/arrêt du PID, station Wi-Fi, AP, port série et préférence MQTT |
| PID de banc antérieur | Trames NTC, consigne et PWM | Réglages à l’encodeur |
| Arduino historique (9600, 8N1) | Trames historiques | Consigne, gains, résistance NTC |
| ESPHome NTC (115200, 8N1) | Trames JSON du banc NTC | Mesure seule |

Le PID de banc applique les mêmes bornes que l’encodeur. Les gains et
les réglages de sonde s’éditent PID arrêté. β est affiché en lecture seule,
comme dans le firmware actuel. L’autorisation de chauffe déclenche aussi
un démarrage immédiat lors du passage de OFF à ON. Le bouton **Arrêter le PID**
agit sur la session en cours. Les champs réseau et série sont mémorisés et
prennent effet au redémarrage. Les mots de passe peuvent être remplacés ou
effacés sans être renvoyés au PC. L’option MQTT mémorise une préférence.

La cible PlatformIO qui expose les commandes PC est `esp32-pid-bench`.
Le binaire peut être compilé avec la commande ci-dessous. Le dossier
[diagnostic](../../firmware/diagnostic/README.md) décrit le montage et
la procédure de mise sur carte.

```powershell
pio run -d firmware/diagnostic -e esp32-pid-bench
```

## Acquisition Micro-Manager

Le moteur MDA de **pymmcore-plus** décide quand demander une consigne,
attend des mesures fraîches et distinctes dans la bande de tolérance,
puis déclenche la prise d’image. Le contrôleur exécute la régulation.
Un changement de consigne peut être attaché à n’importe quel événement
avec `metadata={"temperature_c": ...}`. Chaque image transporte une
mesure prélevée avant l’exposition dans `extra.lab_temperature`.
Ce champ réunit l’identité de liaison, la température, la consigne,
le PWM demandé, le temps de mesure sur l’appareil, la réception UTC
et une estimation conservatrice de l’âge.
Ces métadonnées permettent de relier un palier aux images prises pendant
ce palier. Le moteur utilise des événements logiciels distincts.

Installer l’extra `mda` dans le même environnement Python que
l’application d’acquisition. Exemple avec l’instrument simulé et la
configuration déjà chargée de votre microscope ou de DemoCamera.

```python
from pymmcore_plus import CMMCorePlus
from useq import MDAEvent

from lab_instruments import DeviceSession
from lab_instruments.mda import TemperatureMDAEngine
from lab_instruments.temperature import SimulatedTemperature

core = CMMCorePlus.instance()
core.loadSystemConfiguration()  # Configuration Micro-Manager du poste.
session = DeviceSession(SimulatedTemperature())
engine = TemperatureMDAEngine(core, session, tolerance_c=0.3, stable_s=1, timeout_s=30)
core.mda.set_engine(engine)

core.mda.run([
    MDAEvent(index={"t": 0}, metadata={"temperature_c": 25.0}),
    MDAEvent(index={"t": 1}, min_start_time=20, metadata={"temperature_c": 28.0}),
    MDAEvent(index={"t": 2}, min_start_time=40, metadata={"temperature_c": 26.0}),
])
```

Pour le PID de banc, créer la session avec
`SerialTemperature("COM4", "bench", 115200, "8N1")` et l’utiliser aussi
dans `InstrumentPanel(session)` ou `MainWindow.add_session(session)`.
Une instance possède le COM. Le pupitre et pymmcore-plus peuvent être
embarqués dans le même processus Qt. Une intégration dans deux processus
demanderait un service local propriétaire du port.

Le PID doit être déjà actif. Dès le premier palier, l’ESP32 applique une
consigne temporaire en RAM. L’acquisition la renouvelle toutes les 4 s.
Au terme de l’acquisition, la libération rétablit la consigne mémorisée.
Si les renouvellements cessent, le firmware arrête le PID après 15 s.
Tant que le moteur utilise la session, les réglages du pupitre sont
verrouillés et l’arrêt reste accessible.

## Ajouter un instrument ou une liaison

Un pilote fournit un `Profile` et implémente `Device` avec les opérations
`read`, `write`, `action` et `close`. Une `DeviceSession` sérialise les
requêtes du pupitre et celles du microscope. Les onglets de réglages sont
construits à partir du profil. Un widget de mesures spécialisé peut être
fourni par `overview_factory`. Le pilote série et les tests de protocoles
sont indépendants de Qt.

Lab Assistant sera l’interface web basée sur Home Assistant, hébergée
sur un Raspberry Pi ou un PC. Pour un instrument Wi-Fi, pymmcore-plus
interrogera son API pour obtenir l’état du contrôleur ainsi que l’âge
et la disponibilité de la mesure. Chaque changement de consigne devra
être confirmé par l’instrument. Lab Assistant pourra s’appuyer sur
l’intégration ESPHome pour ses échanges avec le contrôleur. L’API
d’acquisition et les essais de latence restent à réaliser. Le moteur MDA
réutilisera le même contrat de session et les mêmes contrôles de fraîcheur.

| Route | Propriétaire de la liaison | Point d’entrée pour le microscope |
| --- | --- | --- |
| USB / série directe | Session Python du poste | Client local partagé avec le pupitre |
| Wi-Fi, cible future | Lab Assistant sur Raspberry Pi ou PC | API réseau de Lab Assistant |

[Moteurs MDA personnalisés de pymmcore-plus](https://pymmcore-plus.github.io/pymmcore-plus/guides/custom_engine/) · [Architecture Lab Assistant](../../docs/lab-assistant/README.md)
