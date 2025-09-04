# Tableau synthétique d'affectation des broches

Deux types de carte d'extension (*shield*) cohabitent actuellement (01/2024) :

  * "**Shield RC**" : Versions 0.75 à 0.75c, conçues pour une commande des moteurs *via* RoboClaw (RC)
  * "**Shield EPOS**" : Version 0.76, conçue pour une commande des moteurs *via* Maxon EPOS

Dans ce dernier cas, une connexion SPI supplémentaire est nécessaire pour le dialogue avec les cartes de commande EPOS. Cela impose de mobiliser cinq broches de plus sur la grille d'extension de la carte RPi, délocalisant ainsi plusieurs fonctions par rapport aux versions précédentes. Pour faciliter le repérage des broches utiles et de leurs fonctions, ce tableau détaille les affectations pour chacun des deux types de *shield*.

| Broche (1-40) | GPIO (2-27) | Fonction shield RC                | Fonction shield EPOS |
|:-------------:|:-----------:|:---------------------------------:|:--------------------:|
| 3             | 2           | SDA I2C 1                         | *Idem*               |
| 5             | 3           | SCL I2C 1                         | *Idem*               |
| 7             | 4           |                                   |                      |
| 8             | 14          | RC pin 2                          | *Idem*               |
| 10            | 15          | RC pin 3                          | *Idem*               |
| 11            | 17          | DIP 16 : Détrompeur type *shield* | *Idem*               |
| 12            | 18          |                                   | Mosfet               |
| 13            | 27          | DIP 15 : Lancement auto           | *Idem*               |
| 15            | 22          | DIP 14 : Démarrage post-boot      | *Idem*               |
| 16            | 23          | Mosfet                            | DIP 13               |
| 18            | 24          | DIP 13                            | DIP 12               |
| 19            | 10          | MOSI SPI 0                        | *Idem*               |
| 21            | 9           | MISO SPI 0                        | *Idem*               |
| 22            | 25          | DIP 12                            | INT SPI 0            |
| 23            | 11          | SCLK SPI 0                        | *Idem*               |
| 24            | 8           |                                   | CS SPI 0             |
| 26            | 7           |                                   | DIP 11               |
| 29            | 5           |                                   | Bouton 1             |
| 31            | 6           | Bouton 1                          | Bouton 2             |
| 32            | 12          | DIP 10                            | *Idem*               |
| 33            | 13          |                                   | Bouton 3             |
| 35            | 19          | Bouton 2                          | MISO SPI 1           |
| 36            | 16          | DIP 11                            | DIP 9                |
| 37            | 26          | Bouton 3                          | Buzzer               |
| 38            | 20          | DIP 9                             | MOSI SPI 1           |
| 40            | 21          | Buzzer                            | SCLK SPI 1           |

## Légende

**Broche** : numéro de broche « physique » sur la grille d'extension GPIO de la carte RPi, suivant la convention du schéma électronique fourni par le constructeur. Ce numéro est compris entre 1 et 40.

![Numérotation des broches de la grille d'extension](/doc/img/SchematicsExpansionPins.png)

**GPIO** : numéro de port, suivant l'adressage lisible sur le schéma électronique de la carte RPi. Ce numéro est compris entre 2 et 27 (étiquettes commençant par "GPIO").

![Numérotation des ports GPIO](/doc/img/SchematicsGPIOPins.png)

**DIP** : numéro de l'interrupteur dans le bloc DIP, tel qu'écrit en blanc sur le chassis du composant. Ce numéro est compris entre 1 et 8.

![Photo des interrupteurs DIP](/doc/img/PhotoDIPSwitches.jpg){width=60%}

*N.B.* Sur le schéma électronique, les numéros de broche (étiquettes commençant par D) sont compris entre 9 et 16, et suivent la formule : `PIN = 17 - DIP`

![Numérotation des interrupteurs DIP](/doc/img/SchematicsDIPSwitches.png)
