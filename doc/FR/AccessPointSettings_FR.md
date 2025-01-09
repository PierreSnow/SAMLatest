# Paramétrer le point d'accès sans fil

## Principe

Chaque prototype embarque une carte RPi dont le système est configuré pour automatiquement générer un point d'accès, c'est-à-dire un réseau local sans fil auquel d'autres appareils peuvent se connecter. Cette configuration est incluse dans les réglages définis par l'image disque générique déployée sur chaque nouveau prototype. C'est grâce à ce point d'accès qu'un ordinateur distant peut communiquer avec le programme SAM s'exécutant sur un prototype, par exemple pour utiliser l'interface par menus *via* une liaison SSH, observer les signaux EMG avec l'interface Web sur un navigateur, ou encore transmettre au programme des données géométriques issues d'un système Optitrack.

La génération du point d'accès par la carte RPi repose sur deux utilitaires logiciels s'exécutant en arrière-plan (en tant que *daemons*) :

  * HostAPD (`hostapd`)
  * DNSMasq (`dnsmasq`)

## Paramétrage du réseau

Les paramètres du réseau sans fil sont définis dans le fichier `/etc/hostapd.conf`. Les valeurs par défaut sont les suivantes :

```bash
country_code=FR
interface=wlan0
ssid=sam_XX:XX:XX:XX:XX:XX
hw_mode=g
channel=7
macaddr_acl=0
auth_algs=1
ignore_broadcast_ssid=0
wpa=2
wpa_passphrase=ISIR@xflr6
wpa_key_mgmt=WPA-PSK
wpa_pairwise=TKIP
rsn_pairwise=CCMP
```

Le paramètre `interface` définit la carte réseau à utiliser pour générer le point d'accès. Sur la carte RPi, il n'y a qu'une seule carte réseau disponible, donc la valeur de ce paramètre est toujours `wlan0`.

### Méthode d'authentification

  * `auth_algs`
  * `wpa`
  * `wpa_key_mgmt`
  * `wpa_pairwise`
  * `rsn_pairwise`

Il est conseillé de ne pas modifier les valeurs par défaut de ces paramètres, qui définissent WPA2 comme la méthode d'authentification pour se connecter au point d'accès.

  * `macaddr_acl` active ou non la restriction d'accès par adresse MAC (`0`‌ : autorisé sauf si dans liste noire, `1` : refusé sauf si dans liste blanche)
  * `ignore_broadcast_ssid` active ou non la visibilité du nom du réseau. La valeur `0` (visible) est à conserver !

### Identifiants de connexion

  * `ssid` définit le nom du point d'accès, tel qu'il apparaît dans la liste des réseaux sans fil détectés par un appareil externe. La valeur doit être entre guillemets `"` si elle contient des espaces.
  * `wpa_passphrase` définit le mot de passe de connexion, et doit comporter **huit caractères minimum**.

Ainsi, modifier le *SSID* du réseau peut être utile si vous souhaitez le distinguer des points d'accès d'autres prototypes plus facilement qu'à partir de leurs adresses MAC. Évidemment, en cas de modification du *SSID* ou du mot de passe, il est nécessaire de mettre à jour les identifiants enregistrés sur les périphériques se connectant automatiquement au point d'accès.

### Canaux et bandes de fréquences

  * `hw_mode` définit le mode d'émission sans fil.
    * Sa valeur, qui prend la forme d'une unique lettre, fait référénce à l'amendement correspondant de la norme IEEE 802.11.
    * En pratique, ce paramètre détermine la bande de fréquences sur laquelle la carte RPi va émettre.
    * Les valeurs possibles pour la carte RPi modèle 3B+ sont `g` (bande 2,4GHz) et `a` (bande 5GHz).
  * `channel` définit le canal, c'est-à-dire la plage de fréquence que le signal occupera.
    * Cette plage est généralement large de 20MHz.
    * La numérotation des canaux sur la bande 2,4GHz va de 1 à 14, mais seules les valeurs entre 6 et 11 devraient valides pour ce modèle de carte RPi
    * Celle des canaux sur la bande 5GHz est discontinue, et commence à 36 (voir [liste des canaux existants](https://fr.wikipedia.org/wiki/Liste_des_canaux_Wi-Fi#Liste_des_canaux_dans_la_bande_des_5_GHz)).

Pour des réglages plus fins, d'autre paramètres comme `beacon_interval` ou `dtim_period` sont disponibles mais pas indispensables dans le cas général.

## Paramétrage des adresses

Les paramètres relatifs aux adresses IP sont définis dans le fichier `/etc/dnsmasq.conf`. Les valeurs par défaut sont les suivantes :

```
interface=wlan0
dhcp-range=10.0.0.10,10.0.0.100,255.255.255.0,24h
domain=wlan
address=/sam.wlan/10.0.0.1
```

  * De même que précédemment, `interface` conserve toujours sa valeur `wlan0`.
  * `dhcp-range` définit la plage occupée par les adresses IP affectées aux appareils connectés au point d'accès.
    * `10.0.0.10` est le début de la plage.
    * `10.0.0.100` est la fin.
    * `255.255.255.0` est le masque de sous-réseau, qui impose que seul le dernier octet varie d'une adresse à une autre.
    * `24h` est la durée du « bail » durant lequel un périphérique conserve son adresse.
  * `address` définit l'adresse IP de la carte RPi elle-même.
