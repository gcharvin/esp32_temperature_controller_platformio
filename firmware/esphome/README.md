# Firmware ESPHome du contrôleur de température

[temperature-controller.yaml](temperature-controller.yaml) est le firmware du
contrôleur pour PCB A 0.4.1 et PCB B température 0.5.1. Il assure en même
temps la régulation locale, la commande par USB et la connexion Wi-Fi
à Home Assistant. Il partage le code du [Bench PID PlatformIO](../diagnostic/README.md#premier-essai-de-régulation).
Le module métier lit l’ADS1115 toutes les 250 ms, convertit la NTC avec les réglages R25 et β,
calcule le PID avec la même bibliothèque PID_v2 et commande `PWM0` à 500 Hz avec un plafond de 25/255 (9,8 %).
Il coupe la commande sur perte de la sonde, mesure périmée, température maximale ou entrée `FAULT_N` active.
Sous ESPHome, un timer indépendant de la boucle applicative surveille également `ENABLE` lorsque la sortie est active.

À la mise sous tension, les sorties de chauffe restent à zéro pendant
l’autotest. Le PID démarre automatiquement si les contrôles requis passent
et que le paramètre persistant **Heating enable** est sur ON, sa valeur par
défaut. Avec les réglages d’origine, le PID régule autour de 30 °C.
Après un redémarrage demandé par le pupitre ou une mise à jour OTA,
**Start PID** permet de reprendre la régulation. L’autotest LCD, les réglages PID et NTC, le rétroéclairage,
l’essai de chauffe et la sauvegarde/restauration des gains utilisent le code du Bench.
La migration PlatformIO → ESPHome change la table de partitions. Relever
les réglages du contrôleur avant la migration pour pouvoir les ressaisir.

### Interfaces de régulation

- **USB** à 115 200 bauds, 8N1. Le pupitre PC conserve le protocole de
  requêtes `pc: 1`, les échantillons série, les commandes d’heure et
  les fonctions de calibration. Le bail d’acquisition expire après 15 s
  sans renouvellement et coupe le PID. Une libération normale restitue la
  consigne locale. La coupure Wi-Fi ne redémarre pas l’ESP32.
- **LCD et encodeur.** Les paramètres thermiques et le rétroéclairage restent
  accessibles. Pendant le bail USB, l’encodeur affiche `USB acquisition` si
  une modification de contrôle est refusée. L’arrêt local reste disponible.
- **Home Assistant.** L’API expose la température, la validité NTC, le PID,
  le PWM, l’état de contrôle et la réservation USB. Elle permet de régler
  la consigne dans les limites du contrôleur et d’arrêter la chauffe.
  Pendant une acquisition USB ou un essai de chauffe, la consigne confirmée
  est republiée si une écriture est refusée.
- **Maintenance Wi-Fi.** Le pupitre Lab Assistant peut régler le SSID et le
  mot de passe ensemble sur l’USB. Le contrôleur applique le changement
  sans redémarrage. Le point d’accès `Temperature Controller Setup` donne
  aussi accès au portail captif. Le firmware conserve les identifiants saisis
  dans sa mémoire. Une mise à jour OTA déclenchée par
  Device Builder ou par le portail arrête la chauffe, libère la réservation
  et affiche l’avertissement LCD.
  Planifier le transfert hors acquisition. Le pupitre désactive ses fonctions
  d’OTA propres au Bench PlatformIO.

### À faire — Afficher la séquence USB sur le LCD

Dès que le contrôleur accepte la première consigne temporaire de Lab Assistant,
afficher `Sequence USB` sur l’écran principal, sans attendre une action sur
l’encodeur. Garder cet indicateur pendant les paliers et les rampes, avec la
température mesurée et la consigne active lisibles. Un PID qui régule seul
ou une simple connexion USB ne doit pas déclencher cet affichage.

Vérifier sur le banc que l’indicateur disparaît à la fin de la séquence,
à l’annulation, à l’arrêt local et à l’expiration du bail. Les messages de
défaut restent prioritaires. Si le LCD doit distinguer une séquence Lab
Assistant d’une acquisition microscope, prévoir de transmettre cette
information au firmware avec le bail USB.

### Compiler le firmware

Renseigner le fichier local `firmware/esphome/secrets.yaml` avec
`controller_ap_password`, `controller_api_key` et
`controller_ota_password`. La clé API est une valeur aléatoire de 32 octets
encodée en Base64. Les identifiants du réseau Wi-Fi se configurent après
installation sur l’USB ou depuis le portail captif.

Depuis la racine du dépôt sous PowerShell.

```powershell
uvx --python 3.12 --from esphome==2026.11.3 esphome config firmware/esphome/temperature-controller.yaml
uvx --python 3.12 --from esphome==2026.11.3 esphome compile firmware/esphome/temperature-controller.yaml
```

Les fichiers générés se trouvent dans
`.esphome/build/temperature-controller/build/`.

### Vérifications au premier essai

1. Chauffage débranché, vérifier au banc les niveaux ENABLE et PWM0 à la
   mise sous tension et pendant l’autotest. Confirmer le démarrage
   automatique du PID avec une sonde valide et le dialogue USB avec le pupitre.
2. À vide, mesurer le PWM une fois le PID démarré. Confirmer la coupure sur
   arrêt local, NTC débranchée ou en court-circuit, mesure périmée,
   dépassement thermique simulé et `FAULT_N` actif.
3. Prendre un bail USB. Vérifier le refus d’une nouvelle consigne LCD ou
   Home Assistant, puis la coupure à l’expiration du bail. Vérifier la
   continuité de la régulation et de l’USB lors d’une coupure réseau, puis
   tester l’OTA hors acquisition.

## Banc ESPHome NTC sur USB-série

La cible `ntc-usb.yaml` lit la NTC de la carte B température environ une fois par seconde et envoie les mesures au PC via le pont USB/UART de la DevKit ESP32 classique. Elle fonctionne sans réseau, sans identifiants et sans Home Assistant. Le flux série est en lecture seule. La cible commande `ENABLE` (`GPIO27`) et `PWM0` (`GPIO25`) à zéro dès leur initialisation et ne peut pas activer la chauffe.

La lecture utilise l’ADS1115 `0x49`, `AIN0` par rapport à GND, en conversion unique à `128 SPS`, gain `±4,096 V`, sur le bus I²C `GPIO21/GPIO22` à `100 kHz`. Les valeurs nominales du banc sont une excitation de 3,30 V, une résistance de 8,45 kΩ vers GND, une NTC de 15 kΩ à 25 °C et un β de 3 920 K. La température reste indicative avant étalonnage. [Composant ADS1115 ESPHome](https://esphome.io/components/sensor/ads1115/)

### Organisation A/B du firmware

- [PCB A](packages/pcb-a.yaml) définit la DevKit, le brochage vers la carte B, le bus I²C et le port USB-série. Il peut être réutilisé avec une autre carte métier.
- [PCB B température de banc](packages/pcb-b-temperature-bench.yaml) configure l’ADS1115, maintient la chauffe inhibée et produit un événement `pcb_b_temperature_sample` à chaque tentative. L’événement transmet l’horodatage, la tension et la température. La [conversion NTC](../temperature/Ntc.h) est commune à ESPHome et aux cibles diagnostic PlatformIO.
- [Cible `ntc-usb`](ntc-usb.yaml) assemble A et B et relie l’événement de mesure au flux JSON USB. Une future cible peut écouter le même événement et l’exposer à Home Assistant ou à MQTT selon ses besoins.

### Compiler et flasher le banc NTC

Depuis la racine du dépôt sous PowerShell, avec `uv` et Python 3.12. La première compilation télécharge les outils. Les binaires sont générés sous `firmware/esphome/.esphome/build/ntc-usb/`.

```powershell
uvx --python 3.12 --from esphome==2026.11.3 esphome config firmware/esphome/ntc-usb.yaml
uvx --python 3.12 --from esphome==2026.11.3 esphome compile firmware/esphome/ntc-usb.yaml
```

Pour le premier essai, débrancher le chauffage hors tension. Identifier le COM de la DevKit et fermer les autres logiciels qui l’utilisent. Pour flasher, remplacer `COM4` par le port effectivement détecté. Vérifier la configuration USB/VBUS du montage avant de combiner USB et alimentation externe. [Revue alimentation et USB](../../hardware/manufacturing/power_and_usb_review.md#usb-latéral--conserver-le-port-maîtriser-le-vbus)

```powershell
[System.IO.Ports.SerialPort]::GetPortNames()
uvx --python 3.12 --from esphome==2026.11.3 esphome upload firmware/esphome/ntc-usb.yaml --device COM4
uvx --python 3.12 --from pyserial==3.5 pyserial-miniterm COM4 115200 --dtr 0 --rts 0
```

### Lire le flux NTC

Le flux utilise `115200 bauds, 8N1`, sans contrôle de flux. Chaque ligne terminée par LF est un objet JSON. Les messages éventuels de la ROM ou du chargeur au démarrage peuvent précéder les mesures. Un lecteur doit chercher des objets de type `ntc_sample`.

```json
{"type":"ntc_sample","boot_id":"39e16a20","seq":1,"sample_uptime_ms":1047,"ntc_mv":1189.125,"temperature_c":25.000,"measurement_valid":true}
{"type":"ntc_sample","boot_id":"39e16a20","seq":2,"sample_uptime_ms":2047,"ntc_mv":0.125,"temperature_c":null,"measurement_valid":false}
{"type":"ntc_sample","boot_id":"39e16a20","seq":3,"sample_uptime_ms":3047,"ntc_mv":null,"temperature_c":null,"measurement_valid":false}
```

Les exemples illustrent une lecture valide, une tension hors des limites de la sonde et une erreur ADC. Une mesure invalide n’est jamais remplacée par la dernière valeur valide. `boot_id` identifie le démarrage, `seq` compte les tentatives et `sample_uptime_ms` utilise l’horloge monotone de l’ESP32 à la fin de chaque tentative. Ce flux de banc précède le [protocole USB v1](../../docs/lab-assistant/protocol-v1.md#usb-série), qui ajoutera notamment l’identification de l’appareil et les commandes.

### Vérifier le banc NTC sur le prototype

1. Alimenter A et B selon le montage qualifié, chauffage débranché. Mesurer `ENABLE` (TP8) et `PWM0` (TP7) au démarrage, au reset et pendant la lecture. Le logiciel pose les niveaux au début de son initialisation. La mesure doit aussi couvrir l’intervalle entre la mise sous tension et cette initialisation.
2. Ouvrir le port série en l’absence de réseau et de Home Assistant. Vérifier que `seq` augmente, que la période est voisine de 1 s et que la tension et la température évoluent dans le bon sens en réchauffant la sonde. Une résistance étalon de 15 kΩ à la place de la NTC donne environ 1 189 mV et 25 °C avec les valeurs nominales.
3. Redémarrer avec la NTC débranchée puis avec la NTC branchée, en coupant l’alimentation avant chaque changement de câblage. Vérifier la trame à température `null` dans le premier cas et le retour d’une valeur valide dans le second. Si l’ADS1115 manque au démarrage, le firmware émet des trames invalides et il faut redémarrer après avoir rétabli le matériel.
4. Refaire la lecture après une fermeture/réouverture du COM, puis sur l’alimentation externe qualifiée en observant l’énumération du pont, d’éventuels resets et les niveaux des deux sorties.
