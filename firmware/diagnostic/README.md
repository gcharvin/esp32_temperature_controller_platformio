# Diagnostic de banc — A 0.4.1 / B température 0.5.1

Projet PlatformIO **séparé du firmware historique**, destiné à la mise au point.
La cible `esp32-bench` maintient **ENABLE/GPIO27 à zéro en permanence** et
PWM0/GPIO25 à zéro par défaut. Commencer les essais avec **le chauffage
débranché**. Les deux autres cibles permettent de tester la commutation
et la régulation.

## Vérification de la commutation sur charge

La cible distincte `esp32-switch-check` commande la sortie B/J3 pendant un
appui sur le bouton de l'encodeur, pour **deux secondes au maximum**. Elle
attend un relâchement stable avant le premier essai et entre deux appuis.
Elle coupe la commande dès le relâchement. Le LCD affiche la température NTC
et la tension ADC0 en dehors des impulsions. La console à **115200 bauds** horodate les commandes PWM0
et ENABLE au démarrage, à l'activation et à la coupure. La mesure de tension
aux bornes de la charge confirme la commutation réelle.

La console affiche aussi `ADC0` en mV et la température `NTC` de la sonde
sur **B/J4**, jusqu'à quatre fois par seconde entre les impulsions. La
conversion emploie les valeurs nominales **3,3 V**, **8,45 kΩ**, **15 kΩ à
25 °C** et **B ≈ 3 920 K**. La lecture reprend dès la coupure. Pour suivre
l'échauffement, plaquer la NTC contre le dissipateur près d'une MP850,
avec un maintien adapté à la température.

1. Laisser la charge débranchée pendant le flash. En mode USB décrit ci-dessous,
   charger cette cible en remplaçant `-e esp32-bench` par
   `-e esp32-switch-check` dans la commande de flash.
2. Hors tension, raccorder les faisceaux A/B et une résistance de test
   **1 kΩ / 2 W** aux deux contacts de B/J3. Elle dissipe environ **0,58 W à
   24 V**, même si la sortie reste passante en cas de défaut.
   Pour le suivi série, laisser **JP1 ouvert**. Brancher l'USB-C en premier
   pour alimenter la DevKit, puis le 24 V sur B pour alimenter sa logique et
   les périphériques de A. Vérifier ce mode d'abord sans charge sur
   l'exemplaire utilisé. Ouvrir le moniteur avec DTR et RTS à 0.
3. Brancher le voltmètre **aux bornes de la résistance**, puis alimenter B
   en 24 V. Vérifier environ **0 V** au repos. Tenir le bouton enfoncé.
   Le voyant HEAT doit s'allumer et la tension monter près de la tension
   d'entrée pendant l'impulsion, puis retomber à 0 V, même avec le bouton
   maintenu. Vérifier également l'arrêt au relâchement d'un appui plus court.
4. Couper le 24 V, puis l'USB, avant de retirer la charge. Recharger ensuite
   `esp32-bench` pour retrouver le diagnostic du LCD et des capteurs.

Pour une impulsion sur le chauffage réel de ce prototype, deux MP850 de
**5 Ω en série**, fixées à froid sur leur dissipateur, constituent une
charge de **10 Ω**. Vérifier cette valeur hors tension. Sous **24 V**, la
charge appelle **2,4 A** et dissipe environ **28,8 W par résistance** tant
que la sortie est passante. Utiliser une alimentation capable de fournir ce
courant plus celui de la logique. Placer le dissipateur hors du boîtier,
garder la coupure de l'alimentation à portée de main, et effectuer un
premier appui bref sous surveillance. Vérifier la tension aux bornes de la
charge et son retour à zéro avant tout autre essai.

La chauffe prolongée demande une commande de température qui coupe sur
défaut, une protection thermique indépendante et une validation thermique.

## Premier essai de régulation

La cible `esp32-pid-bench` réutilise la bibliothèque PID du firmware
historique. Le LCD et la console à **115200 bauds** affichent la mesure
NTC nominale, la consigne et le rapport cyclique demandé. Le réglage de
banc est **30 °C**, avec **Kp 3**, **Ki 0,15** et **Kd 0** en unités de
pourcentage de sortie, degrés Celsius et secondes. Ces gains sont un
point de départ à ajuster aux relevés du montage.

- Vérifier à vide après flash, avec le chauffage débranché. Laisser JP1
  retiré et l’USB branché pour la console. Rétablir le 24 V de B et vérifier
  que la température est visible. Choisir **Stop PID** et vérifier que
  le PWM revient à zéro et que la LED HEAT s’éteint.
- Après une coupure du 24 V avec l’USB encore alimenté, le firmware
  réinitialise le LCD dès que le bus I²C répond de nouveau.
- Sur une installation neuve, la chauffe démarre automatiquement au
  démarrage de l’ESP32, y compris après un flash, si la sonde est valide
  et sous la limite. Pour les essais à vide, débrancher le chauffage avant
  de démarrer. Le PWM à 500 Hz reste plafonné à **9,8 %**, soit environ
  **5,65 W** dans la paire de 10 Ω sous 24 V. Choisir **Stop PID** dans
  le menu pour couper la commande.
- Vérifier l’arrêt depuis le menu, à la perte de la NTC, sur mesure
  périmée ou lorsque la NTC atteint la **température maximale réglée**.
  Pour l’essai sur charge, fixer la NTC sur le dissipateur près d’une MP850,
  travailler hors boîtier et garder la coupure de l’alimentation accessible.

La tension d’excitation et la courbe NTC restent à étalonner. Le seuil
logiciel correspond à la température mesurée par la sonde et ne remplace
pas une coupure thermique indépendante pour l’utilisation prolongée.

### Essais sur le prototype

Le 10 décembre 2026, sur la version à appui maintenu, avec le 24 V sur B,
JP1 retiré et l’USB sur COM4, un appui a produit une
demande de 9,8 % à 24,5 °C pour une consigne de 30 °C. La demande est
revenue à zéro au relâchement. L’essai de 45 s a également été confirmé
au banc. Le flash du correctif LCD a réussi avec le 24 V maintenu et la
chauffe au repos. Après coupure et retour du 24 V, l’écran est redevenu
lisible sans redémarrage manuel de l’ESP32.

Le 11 décembre 2026, après flash de la version à démarrage automatique
sur COM4, le PID était actif avec une consigne de 30,0 °C et une commande
de 9,8 %. La température NTC est passée de 22,34 à 22,55 °C pendant le relevé.

### Autotest au démarrage

L’écran fait défiler trois pages avant le démarrage du PID. La première
vérifie l’ADC de la carte B et la sonde NTC. La deuxième teste une lecture
du TMP117 et du BH1750 si les modules répondent. La troisième vérifie
l’initialisation du PWM et l’entrée **FAULT_N**, avec la sortie de chauffe
désactivée. Le test ne mesure pas le courant de la charge.

Le bilan **Required checks OK** autorise le démarrage automatique si
**Heating enable** est sur ON. Un capteur optionnel absent est affiché
**not found**. Un défaut de la sonde NTC ou de la commande de chauffe
affiche **Startup check failed** avec la cause et maintient le PID arrêté.
Le bilan est également disponible sur la console série. Le démarrage
respecte le réglage de rétroéclairage mémorisé.

### Écran et navigation

L’écran d’accueil sur 20 colonnes affiche quatre lignes.

```text
Conn: USB      14:32
Set:30.0°C T:22.3°C
PWM: 9.8% /
Program running...
```

- **Clic court** à l’accueil pour faire clignoter la consigne. Tourner
  l’encodeur pour régler par pas de **0,5 °C** et cliquer pour valider.
  La consigne peut être modifiée pendant la régulation.
- **Appui long** à l’accueil pour ouvrir **Menu**. Dans les sous-menus,
  **Back** est la première option. Un appui long remonte d’un niveau ou
  annule une édition.
- **Backlight** règle le rétroéclairage du LCD. Choisir ON ou OFF avec
  l’encodeur, puis cliquer pour valider. Le choix est mémorisé et le PID
  continue de tourner. Le pupitre PC peut aussi rallumer le rétroéclairage.
- **Control parameters** contient **Heating enable**, Kp, Ki, Kd,
  NTC R25 et **Max temperature**. OFF coupe la chauffe immédiatement,
  y compris si le PID tourne, et désactive le démarrage automatique.
  Les autres paramètres de contrôle se règlent PID arrêté.
- **Start PID** et **Stop PID** commandent la session en cours. **PID
  calibration** lance l’essai et permet de restaurer les anciens gains.
  **Diagnostics**
  affiche les défauts de sonde et d’ADC et, si disponible, le TMP117.
  La présence de la charge reste non vérifiée faute de mesure du courant.

La température maximale est réglable de **10 à 40 °C**, avec **40 °C**
par défaut. La consigne reste au moins **1 °C** sous la limite. À la
limite ou en cas de défaut, le PID s’arrête. Après retour d’une mesure
valide, **Start PID** permet de le relancer. Le démarrage automatique se
joue à l’amorçage de l’ESP32.

Les réglages validés sont mémorisés dans la flash. Valeurs initiales de
contrôle : ON, 30 °C, Kp 3, Ki 0,15, Kd 0, R25 15 kΩ, β 3920 K et limite
40 °C. L’ancien écran de calibration NTC est retiré. R25 reste modifiable
et la valeur β déjà mémorisée reste utilisée.

### Network parameters

- **Information** affiche l’IP et la MAC du Wi‑Fi et du point d’accès.
  Tourner pour basculer entre les deux interfaces.
- **WiFi station** mémorise le SSID et le mot de passe. Un SSID vide
  désactive le mode station.
- **Access point** mémorise ON/OFF, SSID, mot de passe et canal (1 à 11).
  L’AP est désactivé à l’origine et exige un SSID et un mot de passe
  d’au moins huit caractères pour démarrer.
- **Serial parameters** règle le débit et le format du port USB‑série,
  par défaut **115200, 8N1**. Modifier aussi le terminal PC après
  redémarrage si ces valeurs changent. La vitesse du bootloader est
  indépendante.
- **MQTT enable** mémorise le choix. Le client MQTT et la connexion à
  un broker restent à intégrer.

Pour éditer les identifiants, tourner pour choisir un caractère ASCII
imprimable et cliquer pour passer au suivant. Le symbole **[_]** marque
la fin du texte. Cliquer dessus enregistre la partie déjà saisie. Un
appui long annule. Les caractères de mot de passe déjà saisis sont
masqués à l’écran. Les identifiants sont enregistrés dans la NVS locale.
Les paramètres réseau et série s’appliquent après redémarrage de l’ESP32.

### Heure et séquence d’acquisition

L’heure est affichée en **hh:mm**, fuseau Europe/Paris. En Wi‑Fi station,
elle est synchronisée via NTP si le réseau donne accès au serveur NTP.
En USB‑série, le pupitre PC transmet l’heure à la connexion, puis toutes
les dix secondes pendant la lecture. L’écran affiche **USB / PC** tant
que cette session est signalée. Il revient à l’interface restante à la
fermeture du pupitre ou après 30 s sans signal. L’écran affiche **--:--**
tant qu’aucune source n’a fourni d’heure. Le type affiché est **WiFi** si
la station est connectée ou qu’un client est associé à l’AP et **USB**
par défaut (le pont USB-série ne signale pas la présence du câble au
firmware). **Lab Assistant** est prioritaire lorsque l’hôte envoie son
signal de présence.

Commandes texte envoyées sur le port série, terminées par un saut de ligne :

| Commande | Effet |
|---|---|
| `TIME <epoch>` | Règle l’heure à partir du timestamp Unix UTC en secondes. |
| `LINK LAB` | Indique une session Lab Assistant. Répéter avant expiration après 30 s. |
| `LINK USB` | Termine l’indication Lab Assistant et rétablit le choix USB ou Wi‑Fi. |
| `LINK PC` | Affiche **USB / PC**. Le pupitre renouvelle ce signal toutes les 10 s. |
| `LINK PC OFF` | Efface l’indication de session PC. |
| `PROGRAM START` | Affiche **Program running...** tant que le PID tourne sans défaut. |
| `PROGRAM STOP` | Retire **Program running...** de la quatrième ligne. |

Ces commandes n’agissent ni sur le chauffage ni sur le PID. Le logiciel
d’acquisition doit signaler le début et la fin. L’écran n’infère pas une
séquence à partir du flux série.

L’indicateur tournant à côté du PWM signale que le PID est actif, même
quand sa commande est à 0 %. Sur la quatrième ligne, un défaut ou un arrêt
du PID est prioritaire sur **Program running...**. **PID stopped** indique
un arrêt normal.
**NTC disconnected**, **NTC short circuit** et **NTC out of range** distinguent
les défauts de sonde. **B offline: check 24V** signale que l’ADC de B est
indisponible. Le 24 V, le faisceau I²C et la carte B peuvent expliquer cet
état. Le 24 V et le courant du chauffage ne sont pas mesurés directement.
Si l’alimentation du LCD disparaît, le message reste consultable par la
console série tant que l’ESP32 est alimenté.

`BenchDisplay.h` gère le LCD et l’encodeur. `BenchHeat.cpp` gère les
mesures et la régulation de B. `BenchNetwork.cpp` gère les interfaces,
l’heure et les signaux envoyés par l’hôte.

### Essai d’auto-réglage du PID

1. Installer la NTC à l’emplacement final et attendre une température stable.
   Enregistrer la sortie du terminal USB-série dans un fichier texte.
2. Arrêter le PID avec **Stop PID** en laissant **Heating enable** sur ON.
   Choisir **PID calibration → Run heat trial**. Le firmware sauvegarde
   les trois gains actuels avant l’essai. Il enregistre 20 s à l’arrêt,
   commande **4,7 % PWM** pendant au plus 120 s, puis observe 120 s de
   refroidissement. Il coupe le PWM dès +3 °C par rapport au départ ou à
   3 °C sous la limite réglée. Les coupures de sécurité restent actives.
   Sélectionner **Cancel trial** pour interrompre l’essai.
3. Le LCD affiche **Trial complete** pour un relevé terminé ou la cause
   de l’arrêt. Analyser le fichier sur le PC. Le script utilise uniquement
   la bibliothèque standard de Python.

   ```powershell
   python firmware/diagnostic/fit_pid_trial.py .\capture.txt
   ```

   **SUCCESS** fournit des gains PI candidats (Kd à zéro) et les paramètres
   estimés du modèle thermique. **ERROR** indique pourquoi le relevé ne
   permet pas de proposer des gains. L’analyse conserve les gains en service.
4. En cas de succès, saisir les gains candidats dans **Control parameters**
   avec le PID arrêté. Relancer le PID et vérifier le dépassement et le
   temps de stabilisation. Au besoin, arrêter le PID puis choisir
   **Restore PID gains**. Le LCD confirme **PID gains restored** ou indique
   l’erreur. Le retour arrière rétablit uniquement Kp, Ki et Kd et n’active
   pas la chauffe. Le dernier essai remplace la sauvegarde précédente.

## Compiler et installer ultérieurement

```powershell
& "$env:USERPROFILE/.platformio/penv/Scripts/platformio.exe" run --project-dir firmware/diagnostic -e esp32-bench
```

La cible est un ESP32 classique 30 contacts/4 Mo avec le brochage décrit dans
`hardware/module_selection.json`, pas un ESP32-C3/S3. Plateforme épinglée
`espressif32@7.1.3`, Arduino2.0.17 utilisé lors de la compilation locale.
La cible `esp32-pid-bench` utilise la bibliothèque PID_v2 épinglée dans
`platformio.ini`. Les autres cibles utilisent les bibliothèques du framework.

Les binaires du diagnostic initial sont dans `release/`, avec SHA256 dans
`hardware/review/diagnostic_firmware_validation.json`. Compiler le projet
pour obtenir les binaires de la révision courante.
Pour un premier flash, utiliser le projet PlatformIO complet, qui applique les
adresses de boot/partition appropriées, plutôt qu'un flash manuel du seul binaire.

Pour installer sur un nouvel exemplaire, sauvegarder son firmware si
nécessaire et utiliser le mode USB de service du dépôt (sources externes
coupées, J1/J6/J7 débranchés, JP1 retiré). Ajouter
`-t upload --upload-port COMx` à la commande avec le port vérifié.

### Avertissement de mise à jour sur le LCD

La cible `esp32-pid-bench` envoie `FLASH PREPARE` avant un téléversement
USB PlatformIO. Le firmware en service arrête la chauffe, allume
temporairement le rétroéclairage et affiche **Flashing… Don't turn off
the device** avant le passage au bootloader. Le LCD doit rester alimenté
pendant l’écriture. L’ancien firmware ignore la commande, donc le premier
flash de cette version se déroule sans avertissement à l’écran.

Une acquisition ou un essai de chauffe en cours fait refuser la
préparation. Si le transfert ne démarre pas, l’écran normal revient au
bout de 15 s et le PID reste arrêté. Si le débit série de l’appareil a
été changé, régler `monitor_speed` sur ce débit. En cas de format autre
que 8N1, ajouter `custom_flash_notice_framing` avec le format choisi dans
la section PlatformIO `esp32-pid-bench`.

### Mise à jour Wi-Fi du Bench PID

Installer une première fois la cible `esp32-pid-bench` par USB, puis
arrêter le PID et configurer la clé OTA dans l’onglet **Firmware** de
[Lab Assistant](../../lab-assistant/README.md#update-the-platformio-bench-pid).
Avant ce premier téléversement, libérer le port COM utilisé par la console
Qt ou Lab Assistant et appliquer le montage USB de service décrit plus haut.

```powershell
& "$env:USERPROFILE/.platformio/penv/Scripts/platformio.exe" run --project-dir firmware/diagnostic -e esp32-pid-bench -t upload --upload-port COMx
```

Pour les mises à jour suivantes, choisir le `firmware.bin` de la cible
`esp32-pid-bench` dans cet onglet. Le serveur du contrôleur écoute sur le
port TCP 8208 lorsque le Wi-Fi et la clé sont configurés.

Le firmware refuse le transfert pendant une acquisition ou un étalonnage.
Il arrête la chauffe avant l’écriture et affiche **Flashing…** sur le
LCD. Il vérifie l’empreinte SHA‑256 avant d’activer la partition écrite.
Après un échec, il rétablit l’écran normal et conserve la partition de
démarrage. Après un succès, il redémarre avec la chauffe arrêtée.

## Utilisation sans USB pendant les mesures alimentées

Après flash, débrancher l'USB. Raccorder hors tension A/B et leurs périphériques,
JP1 remis pour le fonctionnement externe, puis alimenter selon le plan de banc,
chauffage toujours absent. Un point d'accès local **LabDiag-xxxx** apparaît,
mot de passe **LabDiag2026**. Se connecter depuis un ordinateur/téléphone et
ouvrir **http://192.168.4.1**. Il n'y a ni accès Internet ni besoin de Home Assistant.
Le mot de passe est public et réservé au banc de mise au point ; modifier le
code avant tout déploiement dans un environnement partagé.

La page et `/status` sont en lecture seule : présence I²C attendue, mesure ADS1115,
TMP117, BH1750, position brute de l'encodeur, bouton et niveau FAULT_N.
Le navigateur signale une connexion perdue ; ne pas considérer un ancien relevé
comme une mesure en cours. Cette méthode évite de dépendre d'une séparation
USB/VBUS encore non qualifiée sur les DevKit.

## Ce qui est mesuré avec esp32-bench

| Élément | Configuration du diagnostic |
| --- | --- |
| I²C | SDA21/SCL22, 100 kHz, timeout25ms |
| ADS1115 sur B | Adresse0x49, AIN0 par rapport à GND, pleine échelle±4,096V, conversion unique128SPS ; résultat brut et mV |
| TMP117 sur A | Adresse0x48, registre température ; module optionnel |
| BH1750 sur A | Adresse0x23, mode haute résolution continu ; module optionnel, valeur non calibrée pour la fenêtre |
| LCD Freenove | Adresse0x27, sinon0x3F, mapping PCF8574 P3=rétroéclairage ; 20×4 |
| Encodeur | A4/B19/bouton23 ; compteur de transitions, pas un nombre garanti de crans |
| Chauffage | ENABLE27 toujours0 ; PWM25 nul sauf test logique série limité |
| FAULT_N33 | Niveau brut ; sans B il peut flotter. Le comparateur ADS est désactivé : ce n'est pas une protection thermique |

Le rétroéclairage reste à intensité fixe ; extinction après60s sans interaction,
réveil par rotation ou appui. Vérifier le fonctionnement sur le LCD réel.
Un ACK I²C est un indice de présence, pas une preuve d'identité du composant.
Ce programme n'effectue ni PID, ni conversion/calibration NTC, ni tests100W.

## Console série à 115200 bauds

Utilisable en USB seul au départ ; en fonctionnement externe, le monitoring USB
exige la solution VBUS séparée validée dans la revue électrique. Ne pas brancher
un câble USB ordinaire pour consulter les logs sous alimentation centrale.

- `status` : état JSON, dont `adc_valid` ; `null` signale une mesure indisponible.
- `scan` : liste des ACK puis réinitialisation des capteurs/LCD, PWM arrêté.
- `stop` : PWM nul, ENABLE maintenu bas.
- `probe 10` : **PWM logique seulement**,500Hz à10% pendant environ2s. Seules les
  valeurs1…20 sont acceptées. ENABLE reste bas : la LED HEAT et la grille Q1
  doivent rester inactives. Ce n'est pas un essai de la charge de puissance.

Les fonctions de politique vérifient à la compilation la durée, le débordement
de `millis()`, les limites de rapport cyclique et le décodage signé ADS.
La tolérance réelle des temporisations, les communications et les niveaux sur
les PCB restent à essayer. Le premier essai du chauffage demandera un autre
firmware adapté et les protections prévues dans le plan de banc.

Sources techniques : [PlatformIO](https://docs.platformio.org/en/latest/projectconf/sections/env/options/build/build_src_filter.html),
[API LEDC Espressif](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html),
[ADS1115 TI](https://www.ti.com/lit/ds/symlink/ads1115.pdf),
[mapping LCD Freenove](https://github.com/Freenove/Freenove_LCD_Module/blob/main/Freenove_LCD_Module_for_ESP32/Python/Python_Codes/2.1_IIC_LCD2004/I2C_LCD.py).
