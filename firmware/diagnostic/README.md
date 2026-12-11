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
  que la température est visible. Choisir **Arrêter PID** et vérifier que
  le PWM revient à zéro et que la LED HEAT s’éteint.
- Après une coupure du 24 V avec l’USB encore alimenté, le firmware
  réinitialise le LCD dès que le bus I²C répond de nouveau.
- Sur une installation neuve, la chauffe démarre automatiquement au
  démarrage de l’ESP32, y compris après un flash, si la sonde est valide
  et sous la limite. Pour les essais à vide, débrancher le chauffage avant
  de démarrer. Le PWM à 500 Hz reste plafonné à **9,8 %**, soit environ
  **5,65 W** dans la paire de 10 Ω sous 24 V. Choisir **Arrêter PID** ou
  faire un appui long à l’accueil pour couper la commande.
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

### Écran et navigation

L’écran d’accueil affiche la température mesurée par la NTC, la consigne
(`C`), le rapport cyclique PWM commandé et la température du TMP117 s’il
répond. La dernière ligne indique l’action du clic ou l’état de la chauffe.

- Depuis l’accueil, un clic ouvre **Menu**. Sélectionner **Consigne**,
  **Démarrer PID / Arrêter PID**, **Paramètres**, **Calibration NTC**,
  **Diagnostic** ou **Retour** en tournant l’encodeur, puis cliquer.
- Pour régler la consigne directement, tourner à l’accueil jusqu’à voir
  **Clic: consigne**, puis cliquer. Tourner dans l’autre sens remet
  **Clic: menu**. La sélection seule ne change pas la température.
- Dans **Paramètres**, régler **Enable chauffe**, Kp, Ki, Kd, R25 ou la
  température maximale. Choisir OFF coupe la chauffe immédiatement et la
  laisse désactivée après redémarrage. Choisir ON autorise et demande un
  démarrage si les conditions de chauffe sont réunies.
  Dans **Calibration NTC**, régler manuellement R25 et le coefficient β.
  La tension brute ADC0 est affichée pendant l’édition de ces coefficients.
- Pour modifier une valeur, tourner dans son écran puis cliquer pour
  valider. Un appui long annule l’édition. Dans une liste, **Retour** ou
  un appui long remonte d’un niveau.
- **Démarrer PID** et **Arrêter PID** se valident par un clic. Le mode
  Marche maintient la consigne jusqu’à l’arrêt manuel ou à un défaut.
  **Arrêter PID** arrête la session en cours. **Enable chauffe → OFF**
  désactive aussi le prochain démarrage automatique. Les autres réglages
  se modifient quand le PID est arrêté. Un appui long à l’accueil arrête
  le PID, et dans les menus il sert à revenir.

La température maximale démarre à **40 °C**, réglable de **10 à 40 °C** dans
cette version de banc. La consigne est réglable par pas de **0,5 °C** et reste
au moins **1 °C** sous la limite. Abaisser la limite ajuste la consigne si
nécessaire. Quand la NTC atteint la limite, le PID s’arrête. Après un défaut
ou une perte du 24 V détectée alors que l’ESP32 reste alimenté par l’USB,
choisir de nouveau **Démarrer PID** quand la mesure est valide et sous la
limite. Le démarrage automatique se joue au démarrage de l’ESP32.

**Diagnostic** distingue une entrée NTC ouverte, un court-circuit, une
mesure hors plage et un ADC de B indisponible. Une entrée ouverte peut
aussi correspondre à un câble coupé. La présence de la charge est affichée
**non vérifiée** : B ne mesure pas le courant de chauffage. Le pourcentage
PWM décrit la commande, et la LED HEAT suit cette commande.

Les réglages validés sont mémorisés dans la flash de l’ESP32. Les valeurs
initiales sont **ON**, une consigne de **30 °C**, Kp à **3**, Ki à **0,15**,
Kd à **0**, R25 à **15 kΩ**, β à **3920 K** et une limite de **40 °C**.
La calibration s’applique à la mesure affichée et au seuil logiciel. Faire
les premiers essais de menu et de coupure chauffage débranché.

`BenchDisplay.h` gère le LCD et l’encodeur. `BenchHeat.cpp` gère la
mesure de B, le PID et la coupure de la chauffe. `pid_bench.cpp` relie
les deux modules et lit séparément le TMP117 optionnel de A.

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
