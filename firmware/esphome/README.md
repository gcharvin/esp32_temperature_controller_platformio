# Banc ESPHome NTC sur USB-série

La cible `ntc-usb.yaml` lit la NTC de la carte B température environ une fois par seconde et envoie les mesures au PC via le pont USB/UART de la DevKit ESP32 classique. Elle fonctionne sans réseau, sans identifiants et sans Home Assistant. Le flux série est en lecture seule. La cible commande `ENABLE` (`GPIO27`) et `PWM0` (`GPIO25`) à zéro dès leur initialisation et ne peut pas activer la chauffe.

La lecture utilise l’ADS1115 `0x49`, `AIN0` par rapport à GND, en conversion unique à `128 SPS`, gain `±4,096 V`, sur le bus I²C `GPIO21/GPIO22` à `100 kHz`. Les valeurs nominales du banc sont une excitation de 3,30 V, une résistance de 8,45 kΩ vers GND, une NTC de 15 kΩ à 25 °C et un β de 3 920 K. La température reste indicative avant étalonnage. [Composant ADS1115 ESPHome](https://esphome.io/components/sensor/ads1115/)

## Organisation A/B du firmware

- [PCB A](packages/pcb-a.yaml) définit la DevKit, le brochage vers la carte B, le bus I²C et le port USB-série. Il peut être réutilisé avec une autre carte métier.
- [PCB B température de banc](packages/pcb-b-temperature-bench.yaml) configure l’ADS1115, maintient la chauffe inhibée et produit un événement `pcb_b_temperature_sample` à chaque tentative. L’événement transmet l’horodatage, la tension et la température. La [conversion NTC](../temperature/Ntc.h) est commune à ESPHome et aux cibles diagnostic PlatformIO.
- [Cible `ntc-usb`](ntc-usb.yaml) assemble A et B et relie l’événement de mesure au flux JSON USB. Une future cible peut écouter le même événement et l’exposer à Home Assistant ou à MQTT selon ses besoins.

## Compiler et flasher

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

## Lire le flux

Le flux utilise `115200 bauds, 8N1`, sans contrôle de flux. Chaque ligne terminée par LF est un objet JSON. Les messages éventuels de la ROM ou du chargeur au démarrage peuvent précéder les mesures. Un lecteur doit chercher des objets de type `ntc_sample`.

```json
{"type":"ntc_sample","boot_id":"39e16a20","seq":1,"sample_uptime_ms":1047,"ntc_mv":1189.125,"temperature_c":25.000,"measurement_valid":true}
{"type":"ntc_sample","boot_id":"39e16a20","seq":2,"sample_uptime_ms":2047,"ntc_mv":0.125,"temperature_c":null,"measurement_valid":false}
{"type":"ntc_sample","boot_id":"39e16a20","seq":3,"sample_uptime_ms":3047,"ntc_mv":null,"temperature_c":null,"measurement_valid":false}
```

Les exemples illustrent une lecture valide, une tension hors des limites de la sonde et une erreur ADC. Une mesure invalide n’est jamais remplacée par la dernière valeur valide. `boot_id` identifie le démarrage, `seq` compte les tentatives et `sample_uptime_ms` utilise l’horloge monotone de l’ESP32 à la fin de chaque tentative. Ce flux de banc précède le [protocole USB v1](../../docs/lab-assistant/protocol-v1.md#usb-série), qui ajoutera notamment l’identification de l’appareil et les commandes.

## Vérifier sur le prototype

1. Alimenter A et B selon le montage qualifié, chauffage débranché. Mesurer `ENABLE` (TP8) et `PWM0` (TP7) au démarrage, au reset et pendant la lecture. Le logiciel pose les niveaux au début de son initialisation. La mesure doit aussi couvrir l’intervalle entre la mise sous tension et cette initialisation.
2. Ouvrir le port série en l’absence de réseau et de Home Assistant. Vérifier que `seq` augmente, que la période est voisine de 1 s et que la tension et la température évoluent dans le bon sens en réchauffant la sonde. Une résistance étalon de 15 kΩ à la place de la NTC donne environ 1 189 mV et 25 °C avec les valeurs nominales.
3. Redémarrer avec la NTC débranchée puis avec la NTC branchée, en coupant l’alimentation avant chaque changement de câblage. Vérifier la trame à température `null` dans le premier cas et le retour d’une valeur valide dans le second. Si l’ADS1115 manque au démarrage, le firmware émet des trames invalides et il faut redémarrer après avoir rétabli le matériel.
4. Refaire la lecture après une fermeture/réouverture du COM, puis sur l’alimentation externe qualifiée en observant l’énumération du pont, d’éventuels resets et les niveaux des deux sorties.
