# Lab Assistant Protocol — proposition v1

Statut : **spécification proposée, non implémentée**, 7 novembre 2026.
`v: 1` désigne la version majeure sur le fil ; le document reste révisable
avant la première implémentation. Un client refuse une version majeure inconnue.
Les exemples sont des échanges fictifs, pas des commandes du firmware actuel.

## Encodage et identité

- JSON UTF-8 strict, nombres finis uniquement, pas de NaN/Infinity. Mesure
  invalide : `null` avec indicateur de validité faux ; jamais une fausse valeur 0.
- Objet de taille maximale **4 096 octets encodés**, hors fin de ligne USB.
  Pas de fragmentation v1 ; capacités et limites restent dans cette taille.
- Champs communs : `v`, `type`, `device_id`. Les champs obligatoires sont décrits
  ci-dessous ; les champs supplémentaires sont ignorés pour permettre l'évolution.
  Types JSON stricts, pas de conversion implicite de chaînes vers des nombres.
- `device_id` : identifiant stable provisionné, motif `[a-z0-9][a-z0-9_-]{0,63}` ;
  identique sur USB et MQTT, indépendant du port COM et du nom convivial.
- `boot_id` : UUID aléatoire renouvelé à chaque démarrage de l'ESP32.
- `client_id` : UUID propre à chaque instance de client/passerelle, même motif
  d'identifiant autorisé. `request_id` : UUID neuf par opération logique.
- `uptime_ms` : entier monotone 64 bits depuis le boot, avec extension du
  compteur matériel pour éviter un retour à zéro au débordement de `millis()`.
  Ce n'est pas une date UTC. Les compteurs restent inférieurs à 2^53.

## USB-série

Profil proposé : **115 200 bauds, 8N1**, sans contrôle de flux ; une ligne JSON
compacte terminée par LF. CR avant LF est toléré. Une ligne trop longue est
abandonnée jusqu'au prochain LF. Tampon partiel abandonné après 1 s sans octet.
Une erreur de parsing ne doit jamais bloquer le contrôle ou activer une sortie.

Les logs ne se mélangent pas au protocole : autre sortie, ou messages JSON
`type: "log"` optionnels que le client peut ignorer. Les messages ROM de boot
peuvent précéder le protocole ; le client cherche ensuite une réponse `hello`
valide et ne déduit pas une identité d'une chaîne de log.

À l'ouverture : DTR/RTS inactifs si possible, attente du démarrage si nécessaire,
`hello`, vérification identité/version, `get_state`, puis acquisition explicite
du contrôle. Ne jamais réactiver automatiquement le chauffage après reset.
Un seul processus possède le port ; les autres passent par une passerelle.
Le protocole historique 9 600 bauds n'est pas compatible : mode legacy explicite
si nécessaire, sans détection automatique au moyen de commandes d'actionnement.

## MQTT

MQTT 3.1.1 suffit ; pas de dépendance aux propriétés MQTT 5.
Préfixe par appareil : `labassistant/v1/<device_id>`.

| Sujet suffixe | Émetteur → destinataire | QoS demandé | Retain |
| --- | --- | --- | --- |
| `/request/<client_id>` | Client → appareil | 1 | non |
| `/reply/<client_id>` | Appareil → client | 1 | non |
| `/state` | Appareil → observateurs | 0 | non |
| `/event` | Appareil → observateurs | 1 | non |
| `/availability` | Appareil / Last Will → observateurs | 1 | oui |
| `/descriptor` | Appareil → observateurs | 1 | oui |

Pour chaque message requête/réponse, `client_id` et `device_id` doivent correspondre
au sujet. Réponses publiées uniquement dans ce préfixe fixe, sans sujet de réponse
arbitraire fourni par le client. Les droits du broker limitent chaque client à
ses propres requêtes/réponses et aux données autorisées ; TLS selon le réseau.
Les identifiants et jetons d'arbitrage ne remplacent pas l'authentification.

L'appareil et les clients utilisent des sessions non persistantes : pas de file
de commandes hors ligne. Aucune commande retenue ; l'appareil rejette tout
message request livré avec le drapeau retained. Ce contrôle ne suffit pas à lui
seul à garantir l'absence de rétention : appliquer aussi politique broker,
sessions propres et échéances. QoS 1 peut dupliquer un message ; un PUBACK
MQTT n'est jamais une confirmation d'exécution de l'appareil.

Disponibilité : payload texte `online` / `offline` ; Last Will `offline`,
publication `online` après initialisation des communications. `online` ne
signifie pas capteur valide ni chauffage autorisé. Le descripteur retenu est
informatif ; il ne prouve pas que l'appareil est actuellement accessible.

## Requêtes et réponses

Requête obligatoire : champs communs, `type: "request"`, `client_id`,
`request_id`, `op`, `args` (objet, éventuellement vide).
Réponse obligatoire : champs communs, `type: "reply"`, mêmes identifiants,
`boot_id`, `uptime_ms`, `status` (`ok` ou `error`) et `result` ou `error`.

| Opération | Arguments | Préconditions / résultat |
| --- | --- | --- |
| `hello` | `{}` | Sans bail ; identité, boot, uptime, version firmware, profil, propriétés et limites |
| `get_state` | `{}` | Sans bail ; état complet courant dans `result` |
| `claim_control` | `ttl_ms` entre 1 000 et 30 000 | Aucun propriétaire ; rend un jeton opaque et l'échéance appareil |
| `renew_control` | `ttl_ms`, `lease_token` | Même propriétaire et bail encore valide ; prolonge le bail |
| `release_control` | `lease_token` | Même propriétaire ; désactive les sorties du profil température et libère le bail |
| `set` | `values` (objet nom → valeur), `lease_token` | Bail valide ; validation intégrale puis application atomique des propriétés |
| `stop` | `{}` | Sans bail ; coupe les sorties, invalide le bail, publie l'état ; ne réarme rien |
| `clear_fault` | `lease_token` | Cause absente et contrôles locaux satisfaits ; reste désactivé |

Toutes les opérations sauf `hello` et `get_state` exigent aussi
`target_boot_id` et `expires_at_uptime_ms`. L'échéance doit être future et à
au plus 30 000 ms de l'uptime courant de l'appareil. Elle évite d'appliquer une
ancienne commande après un retard réseau ou un changement de boot. Le client
la calcule à partir d'un échange frais : RTT borné par son timeout, marge
conservatrice et resynchronisation périodique ; si l'incertitude consomme la
fenêtre choisie, renouveler la lecture plutôt qu'envoyer la commande.
Les cibles de timeout initiales sont 2 s en USB, 5 s en MQTT, à mesurer au banc.

Une commande qui expire entre réception et exécution est rejetée. `stop` reste
soumis au boot/à l'échéance sur le réseau ; l'arrêt physique/local demeure
indépendant. À expiration du bail, couper les sorties avant toute réattribution.
Le bail porte sur `(client_id, lease_token)` et traverse les transports :
changer de transport ne crée pas un deuxième propriétaire.

L'encodeur utilise le même arbitrage. Sans bail distant, il peut prendre un bail
local renouvelé par l'interaction ; pendant un bail distant, la modification
est refusée et le propriétaire est affiché. L'arrêt local invalide tous les baux.

### Déduplication

Conserver en RAM les résultats des opérations mutantes par
`(client_id, request_id)` pendant au moins 120 s, **sur les deux transports**,
au maximum 64 opérations mutantes nouvelles par fenêtre de 120 s. Les lectures
`hello` et `get_state`, sans effet, ne sont pas mises en cache et rendent l'état
actuel à chaque appel. Si le stockage requis est plein, refuser les nouvelles écritures avec
`BUSY` sans évincer une entrée encore protégée. Exception prioritaire : un `stop`
valide coupe toujours les sorties, même si le cache est plein ; il est idempotent
et sa réponse peut alors être reconstruite sans stockage. Même identifiant et contenu :
renvoyer le résultat sans réexécuter. Contenu différent : `ID_CONFLICT`.
Valider taille, routage et structure avant mise en cache. Un retry réutilise le
message original, échéance comprise. Les limites annoncées dans `hello` doivent
être compatibles avec les capacités mémoire réellement mesurées.

Pas de promesse « exactly once » après panne : le cache disparaît au reset.
Le nouveau `boot_id` invalide les anciennes écritures. Après timeout, le client
lit l'état avant de décider d'une nouvelle opération ; il ne transforme pas
automatiquement une action incertaine en une autre commande avec nouvel UUID.

### Réponse et erreurs

`ok` sur `set` confirme la configuration appliquée, pas l'atteinte de la
température cible. La stabilisation est une condition d'expérience distincte.
Pas d'opération longue asynchrone v1 ; toute commande nécessitant un calcul
long devra être ajoutée avec un cycle de vie explicite.

Erreurs : `INVALID_REQUEST`, `UNSUPPORTED_VERSION`, `UNKNOWN_OP`,
`UNKNOWN_PROPERTY`, `READ_ONLY`, `OUT_OF_RANGE`, `NOT_OWNER`, `BUSY`,
`STALE_BOOT`, `EXPIRED`, `ID_CONFLICT`, `SENSOR_INVALID`, `FAULT_ACTIVE`,
`INTERNAL_ERROR`. `error` contient `code` et `message` ; jamais d'application
partielle sur erreur. Sans identifiants valides, abandonner la requête et
compter l'erreur ; ne pas construire une réponse non routable.

## Profil température initial proposé

`hello.result` annonce `profile: "temperature.v1"`, les révisions A/B configurées,
les transports, cadence d'état et délais de fraîcheur, limites de messages/cache,
et chaque propriété avec type, unité, accès et bornes. Pas d'identification
automatique de B revendiquée : pas d'EEPROM d'identité supposée sur la B actuelle.

| Propriété | Type / unité | Accès et sens |
| --- | --- | --- |
| `temperature_c` | nombre ou null / °C | Lecture, mesure NTC calibrée |
| `ambient_temperature_c` | nombre ou null / °C | Lecture, TMP117 optionnel ; indépendant de la validité NTC |
| `setpoint_c` | nombre / °C | Écriture avec bail ; proposition initiale 20–40, à qualifier |
| `enabled` | booléen | Écriture avec bail ; `true` exige une mesure valide et aucun défaut |
| `output_percent` | nombre / % | Lecture, rapport cyclique commandé 0–100, pas une puissance mesurée |
| `fault` | chaîne | Lecture, `none` ou code de défaut mémorisé |

Les gains PID et calibrations restent hors écritures publiques v1 ; leur
configuration se fait en maintenance, sorties désactivées. Les consignes
ordinaires restent en RAM ; pas d'écriture NVS à chaque commande ou renouvellement.
La configuration persistante est une opération distincte à concevoir.

Les propriétés de lecture sont dans `state.values`. `state` contient aussi
`boot_id`, `uptime_ms`, `seq`, `sample_uptime_ms`, `measurement_valid`,
`control_owner` (client ou null) et `lease_expires_uptime_ms` (entier ou null).
`seq` augmente à chaque état émis dans un boot, même si la valeur ne change pas.
`sample_uptime_ms` est l'instant de la mesure NTC, pas celui de la publication.
Un `get_state` rend le même contenu avec `type: "state"` dans `result`.

Cadence initiale proposée : état toutes les 1 s et sur changement important,
timeout de fraîcheur client 3 s. Ces cibles ne fixent pas la cadence PID ni celle
de l'ADC, à qualifier séparément. Le descripteur annonce aussi un
`max_sample_age_ms` : proposition initiale 1 500 ms. Au-delà de ce délai depuis
la dernière conversion NTC réussie, l'appareil invalide la mesure et mémorise
`sensor_stale`, même si les communications fonctionnent encore. Le seuil reste
à qualifier avec la cadence réelle du capteur et du contrôle.
Une mesure NTC invalide coupe ENABLE,
met `temperature_c: null`, `measurement_valid: false`, `enabled: false` et un
défaut ; `sample_uptime_ms` conserve l'instant de la dernière tentative.
L'âge de réception et l'âge de mesure sont tous deux contrôlés ; ne pas rafraîchir
une mesure parce qu'un état ancien a été reçu tardivement.

`event` reprend identité, boot, uptime et ajoute `code` et `details` :
`fault_changed`, `control_changed`, `stopped`. L'état complet fait autorité ;
la perte d'un événement ne doit pas rendre une transition invisible.
Les horodatages UTC et leur incertitude seront une extension ; le PC conserve
dès v1 son heure UTC de réception et son horloge monotone pour chaque échantillon.

## Exemples de messages

Pour la lisibilité, ces objets sont indentés ; en USB, chacun occupe une ligne.

```json
{"v":1,"type":"request","device_id":"temp-001","client_id":"71f039c1-20fe-454e-b0ec-d7bdfe10d001","request_id":"6cd61e8d-0915-436c-85bc-2aa1a9979001","op":"hello","args":{}}
```

Après `hello`, le client connaît le boot et l'uptime. Exemple de prise de contrôle :

```json
{"v":1,"type":"request","device_id":"temp-001","client_id":"71f039c1-20fe-454e-b0ec-d7bdfe10d001","request_id":"6cd61e8d-0915-436c-85bc-2aa1a9979002","target_boot_id":"4fc14ed0-084c-48ee-ac32-25ab97fab001","expires_at_uptime_ms":17000,"op":"claim_control","args":{"ttl_ms":15000}}
```

```json
{"v":1,"type":"reply","device_id":"temp-001","client_id":"71f039c1-20fe-454e-b0ec-d7bdfe10d001","request_id":"6cd61e8d-0915-436c-85bc-2aa1a9979002","boot_id":"4fc14ed0-084c-48ee-ac32-25ab97fab001","uptime_ms":12000,"status":"ok","result":{"lease_token":"example-opaque-token","lease_expires_uptime_ms":27000}}
```

```json
{"v":1,"type":"request","device_id":"temp-001","client_id":"71f039c1-20fe-454e-b0ec-d7bdfe10d001","request_id":"6cd61e8d-0915-436c-85bc-2aa1a9979003","target_boot_id":"4fc14ed0-084c-48ee-ac32-25ab97fab001","expires_at_uptime_ms":18000,"op":"set","args":{"lease_token":"example-opaque-token","values":{"setpoint_c":32.0,"enabled":true}}}
```

```json
{"v":1,"type":"state","device_id":"temp-001","boot_id":"4fc14ed0-084c-48ee-ac32-25ab97fab001","uptime_ms":14000,"seq":14,"sample_uptime_ms":13950,"measurement_valid":true,"control_owner":"71f039c1-20fe-454e-b0ec-d7bdfe10d001","lease_expires_uptime_ms":27000,"values":{"temperature_c":31.8,"ambient_temperature_c":22.4,"setpoint_c":32.0,"enabled":true,"output_percent":28.0,"fault":"none"}}
```

```json
{"v":1,"type":"reply","device_id":"temp-001","client_id":"71f039c1-20fe-454e-b0ec-d7bdfe10d001","request_id":"6cd61e8d-0915-436c-85bc-2aa1a9979004","boot_id":"4fc14ed0-084c-48ee-ac32-25ab97fab001","uptime_ms":15000,"status":"error","error":{"code":"OUT_OF_RANGE","message":"setpoint_c must be between 20 and 40"}}
```
