# Affecter un nom statique à un composant USB

## Principe

Parmi les composants utilisés par nos prototypes, plusieurs sont connectés en USB à la carte RPi, que ce soit *via* un câble ou un dongle Bluetooth. Par défaut, le système hébergé par la carte leur affecte des noms qui peuvent dépendre de l'ordre dans lequel ils ont été connectés, et sont susceptibles de varier d'un démarrage à l'autre, même dans des conditions identiques. Or, il est nécessaire que le programme SAM puisse distinguer ces composants les uns des autres et les retrouver toujours sous le même nom. Additionnellement, il est utile de pouvoir les identifier par des noms plus clairs que ceux affectés par défaut par le système. Cela s'obtient en affectant à ces composants des noms statiques, c'est-à-dire des noms qui resteront constants indépendamment de l'ordre de branchement ou d'initialisation.

Dans l'image système pré-configurée pour nos prototypes, il existe déjà un ensemble de noms statiques définis pour les capteurs inertiels externes (x-IMU et ngIMU), les dongles Bluetooth du bracelet Myo et de la main Taska, ainsi que l'interface USB-série FTDI vers les mains TouchBionics. Ce tutoriel détaille le processus permettant d'étendre cet ensemble à d'autres noms statiques et d'autres composants. On s'appuiera ici sur le cas du dongle Taska à des fins d'illustration, sachant que ce processus peut tout à fait être employé avec n'importe quel appareil connecté en USB.

**N.B.** Toutes les commandes présentées sont à exécuter **sur le système hébergé par la RPi** *via* SSH.

## Identifier le composant parmi les appareils USB

La commande `lsusb` liste les appareils détectés sur les ports USB de la carte. En l'exécutant une fois avant et une fois après l'insertion du dongle, il est possible d'identifier celui-ci parmi l'ensemble des appareils :

```sh
# Avant
Bus 001 Device 001: ID 1d6b:0002
Bus 001 Device 003: ID 0424:2514
Bus 001 Device 002: ID 0424:2514
Bus 001 Device 004: ID 0424:7800

# Après
Bus 001 Device 005: ID 2458:0001
Bus 001 Device 001: ID 1d6b:0002
Bus 001 Device 003: ID 0424:2514
Bus 001 Device 002: ID 0424:2514
Bus 001 Device 004: ID 0424:7800
```

La ligne apparue après l'insertion du dongle se décompose ainsi :

  * `Bus 001` - Le bus USB intégré à la carte RPi, auquel sont associés les quatre ports disponibles.
  * `Device 005`  - Numéro affecté au composant lors de son initialisation. Les numéros 1 à 4 ne sont jamais disponibles et correspondent à des composants internes.
  * `ID 2458:` - *Vendor ID* correspondant au fabricant.
  * `0001` - *Product ID* correspondant au composant.

On peut retrouver ces informations en exécutant la commande `dmesg | grep usb` qui filtre les messages système pour n'afficher que ceux incluant le mot-clé
`usb`. Dans les dernières lignes de la sortie de cette commande, on lit des attributs du dernier composant USB à avoir été initialisé, qui devraient être présentés sous cette forme :

```sh
[  834.126169] usb 1-1.2: new full-speed USB device number 5 using dwc_otg
[  834.273719] usb 1-1.2: New USB device found, idVendor=2458, idProduct=0001, bcdDevice= 0.01
[  834.273734] usb 1-1.2: New USB device strings: Mfr=1, Product=2, SerialNumber=3
[  834.273741] usb 1-1.2: Product: Low Energy Dongle
[  834.273746] usb 1-1.2: Manufacturer: Bluegiga
[  834.273750] usb 1-1.2: SerialNumber: 1
```

La première ligne confirme le numéro du port accueillant le dongle. La deuxième ligne confirme les *vendor ID* et *product ID* précédemment identifiés. La troisième et la dernière incluent des numéros de série différents, ce qui est ambigu à ce stade. Enfin, l'en-tête de chaque ligne contient l'horodatage du message ainsi que le numéro du composant affecté par le noyau : `usb 1-1.2`.

De même que précédemment, exécuter la commande `ls /dev/` une fois avant et une fois après l'insertion du dongle permet d'identifier sous quel nom celui-ci apparaît, parmi les (nombreux) composants internes et externes détectés par la carte. Lors de la configuration initiale d'une nouvelle carte RPi, le dongle devrait apparaître en tant que `ttyACM0` s'il est branché seul. Connaissant ce nom, on peut obtenir la liste complète des attributs du composant associé, ainsi que de ses composants parents, avec la commande `udevadm info --name=/dev/ttyACM0 --attribute-walk`. Parmi ces parents, on s'intéresse avant tout à celui qui est identifié par le même numéro que dans les messages système :

```sh
looking at parent device '/devices/platform/soc/3f980000.usb/usb1/1-1/1-1.2':
  KERNELS=="1-1.2"
  SUBSYSTEMS=="usb"
  DRIVERS=="usb"
  […]
  ATTRS{manufacturer}=="Bluegiga"
  […]
  ATTRS{idProduct}=="0001"
  […]
  ATTRS{idVendor}=="2458"
  […]
  ATTRS{serial}=="1"
  […]
  ATTRS{devpath}=="1.2"
```

Ne sont reportées ici que les lignes qui nous intéressent. On y retrouve donc le nom du fabricant, le *product ID*, le *vendor ID*, et le numéro de série (qui semble être 1 et non 3). C'est à partir de ces informations que le système va être en mesure de distinguer si le composant apparaissant en tant que `ttyACM0` est bien un dongle Taska, ou un autre appareil. Il a d'ailleurs été observé que tous les dongles Taska en notre possession apparaissent avec le même numéro de série. Cela ne pose pas de problème ici, car le dongle n'est jamais connecté en plus d'un exemplaire à la fois. L'attribut `devpath`, quant à lui, identifie le port physique sur lequel le composant est branché. Cela peut être utile pour distinguer plusieurs exemplaires du même composant, qui ne seraient pas distingués par leur numéro de série et seraient toujours branchés aux mêmes ports.

## Créer un lien symbolique

Dès lors qu'un composant est identifiable de manière unique par ses attributs, il est possible de lui affecter toujours le même nom (par exemple, `/dev/taska` pour le dongle). On parle alors de **nom statique**, car celui-ci reste constant même si l'on débranche-rebranche le composant, ou que d'autres composants ont été insérés avant lui. Cela s'obtient en créant un lien symbolique qui pointe, depuis le nom statique, vers le composant identifié par un ensemble donné d'attributs. Pour ce faire, on configure *udev*, le gestionnaire de périphérique de Linux, en créant une règle personnalisée. Celle-ci est à écrire dans le fichier `/etc/udev/rules.d/98-sam.rules` du système hébergé par la carte RPi. Dans l'image système pré-configurée, ce fichier comporte déjà 8 règles, qui offrent des exemples de la syntaxe de rédaction à respecter :

```sh
SUBSYSTEM=="tty", ATTRS{idVendor}=="2458", ATTRS{idProduct}=="0001", ATTRS{serial}=="1", ATTRS{devpath}=="1.2", SYMLINK+="taska"
```

La règle commence par la condition `SUBSYSTEM=="tty"`, qui ne correspond à aucune des lignes détaillées plus haut mais n'est pas une confusion avec la ligne `SUBSYSTEMS=="usb"`. Dans un cas comme dans l'autre, la règle serait valide, mais les comportements seraient différents vis-à-vis de la chronologie des événements déclenchés par l'insertion du dongle. En l'occurrence, il semblerait que le premier cas soit préférable (mais je ne saurais pas expliquer le détail du pourquoi…). D'autre part, la dernière partie de la règle spécifie également une valeur de l'attribut `devpath`, ce qui signifie que le lien symbolique ne sera créé que si le dongle est branché sur un port physique précis.

Enfin, il est à noter que ce lien symbolique ne remplace pas le nom `/dev/ttyACM0`. Il offre simplement un chemin fiable et sans ambiguité vers un composant donné, tandis que le nom affecté par défaut par le système pourrait aussi bien être `ttyACM1` si un autre composant d'un type similaire a été connecté avant.

## Tester le lien symbolique

Le chargement de la règle qui vient d'être écrite peut se faire en exécutant la commande `udevadm trigger`, pour s'épargner un redémarrage de *udev* voire du système complet. Quand le dongle est inséré, on vérifie ensuite que le lien symbolique a été créé et pointe bien vers le bon composant, avec la commande `ls -l /dev/taska`. Si tout s'est bien passé, on devrait obtenir une sortie de ce genre :

```sh
lrwxrwxrwx 1 root root 30 Jun 23 13:48 /dev/taska -> ttyACM0
```

La première partie indique les permissions associées au nom statique. La dernière partie confirme le lien créé entre le nom statique et le composant. Un test supplémentaire peut être réalisé avec la commande `udevadm test -a -p  $(udevadm info -q path -n /dev/taska)`. La sortie de cette commande devrait correspondre au composant vers lequel le nom statique pointe.
