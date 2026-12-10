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
  que la température est visible et la LED HEAT éteinte au repos.
- Après une coupure du 24 V avec l’USB encore alimenté, le firmware
  réinitialise le LCD dès que le bus I²C répond de nouveau.
- Maintenir le bouton pour demander la chauffe. Le PWM à 500 Hz est
  plafonné à **9,8 %**, soit environ **5,65 W de moyenne maximale** dans
  la paire de 10 Ω sous 24 V. Relâcher pour arrêter. Un essai se termine
  automatiquement après **45 s** et demande un nouvel appui.
- Vérifier l’arrêt au relâchement, à la perte de la NTC, sur mesure
  périmée ou à **35 °C** sur la sonde. Pour l’essai sur charge, fixer la
  NTC sur le dissipateur près d’une MP850, travailler hors boîtier et
  garder la coupure de l’alimentation accessible.

La tension d’excitation et la courbe NTC restent à étalonner. Le seuil
logiciel correspond à la température mesurée par la sonde et ne remplace
pas une coupure thermique indépendante pour l’utilisation prolongée.

### Essais sur le prototype du 10 décembre 2026

Avec le 24 V sur B, JP1 retiré et l’USB sur COM4, un appui a produit une
demande de 9,8 % à 24,5 °C pour une consigne de 30 °C. La demande est
revenue à zéro au relâchement. L’essai de 45 s a également été confirmé
au banc. Le flash du correctif LCD a réussi avec le 24 V maintenu et la
chauffe au repos. Après coupure et retour du 24 V, l’écran est redevenu
lisible sans redémarrage manuel de l’ESP32.

### Réglages à ajouter

- Régler la consigne à l’encodeur et afficher la valeur choisie sur le LCD.
- Ajouter un menu pour consulter et modifier **Kp**, **Ki** et **Kd**.
- Ajouter le réglage de **R25**, la résistance nominale de la NTC à 25 °C,
  initialisée à **15 kΩ**.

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
