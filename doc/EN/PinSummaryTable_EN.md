# Summary table of pin allocation

Two types of expansion board ("shield") coexist to this day (01/2024):

  * "**Shield RC**" : Versions 0.75 to 0.75c, designed to control actuators *via* RoboClaw (RC)
  * "**Shield EPOS**" : Version 0.76, designed to control actuators *via* Maxon EPOS

In the latter case, an additional SPI connection is required in order to interact with the EPOS boards. This makes it necessary to employ five more pins from the RPi board's expansion grid, thus allocating several features to different pins with respect to previous versions. To make it easier to identify the useful pins and their roles, this table details the pin allocation for each of the two types of shield.

| Pin (1-40) | GPIO (2-27) | Role shield RC                  | Role shield EPOS |
|:----------:|:-----------:|:-------------------------------:|:--------------------:|
| 3          | 2           | SDA I2C 1                       | *Idem*               |
| 5          | 3           | SCL I2C 1                       | *Idem*               |
| 7          | 4           |                                 |                      |
| 8          | 14          | RC pin 2                        | *Idem*               |
| 10         | 15          | RC pin 3                        | *Idem*               |
| 11         | 17          | DIP 16 : Selector type *shield* | *Idem*               |
| 12         | 18          |                                 | Mosfet               |
| 13         | 27          | DIP 15 : Autostart              | *Idem*               |
| 15         | 22          | DIP 14 : Post-boot call         | *Idem*               |
| 16         | 23          | Mosfet                          | DIP 13               |
| 18         | 24          | DIP 13                          | DIP 12               |
| 19         | 10          | MOSI SPI 0                      | *Idem*               |
| 21         | 9           | MISO SPI 0                      | *Idem*               |
| 22         | 25          | DIP 12                          | INT SPI 0            |
| 23         | 11          | SCLK SPI 0                      | *Idem*               |
| 24         | 8           |                                 | CS SPI 0             |
| 26         | 7           |                                 | DIP 11               |
| 29         | 5           |                                 | Button 1             |
| 31         | 6           | Button 1                        | Button 2             |
| 32         | 12          | DIP 10                          | *Idem*               |
| 33         | 13          |                                 | Button 3             |
| 35         | 19          | Button 2                        | MISO SPI 1           |
| 36         | 16          | DIP 11                          | DIP 9                |
| 37         | 26          | Button 3                        | Buzzer               |
| 38         | 20          | DIP 9                           | MOSI SPI 1           |
| 40         | 21          | Buzzer                          | SCLK SPI 1           |

## Légende

**Broche** : number of the "physical" pin on the RPi board's expansion grid, following the numbering convention in the schematics provided by the manufacturer. This number is in the 1-40 range.

![Pin numbering on the expansion grid](/doc/img/SchematicsExpansionPins.png)

**GPIO** : number of the port, following the allocation appearing in the RPi board's schematisc.This number is in the 2-27 range (labels starting with "GPIO").

![GPIO port numbering](/doc/img/SchematicsGPIOPins.png)

**DIP** : pin number on the DIP switch block, following the numbering convention in the shield's schematics. This number is in the 9-16 range (labels starting with a D).

![DIP switch numbering](/doc/img/SchematicsDIPSwitches.png){height=30%}

*N.B.* The switch number, as readable in white characters on the component's outer shell, is: `INT = 17 - DIP`

![DIP switch picture](/doc/img/PhotoDIPSwitches.jpg)