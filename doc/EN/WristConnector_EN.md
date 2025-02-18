# Connectors on a wrist rotator

## Basics

On a prosthetic wrist rotator compatible with the *Quick Disconnect Wrist* standard, each end (distal and proximal) includes electrical terminals to transmit power and signals to the hand:

  * The distal end has a coaxial plug with 4 rings, designed to be inserted into a prosthetic hand
  * The proximal end has several pins grouped by 2 or 3, laid out on the rotator's perimeter and on which are plugged female "bean" connectors

These connectors take their name from their slightly curved shape, which allows them to follow the curvature of the circle across which they are laid out, but also to disambiguate their plugging orientation.

## Coaxial plug

The plug's metallic rings, from the most proximal (near the base) to the most distal (far from the base), correspond to these signals:

  * GND - Ground
  * VCC - 7.4V power supply
  * EMG1 - Analog signal for hand opening
  * EMG2 - Analog signal for hand closing

![Functions of the coaxial plug's rings](/doc/img/CoaxialPlugRings.png)

## "Bean" connectors

### Groups

The pins on the rotator's perimeter are grouped by 2 or 3. A group of 2 pins corresponds to either a GND-VCC pair, or inputs for the control of the rotator's motor (not applicable here). A group of 3 always includes a signal pin as well as a GND-VCC pair side-by-side, with the GND pin in the the middle of the group. In practice, we only use groups of 3 to transmit signals to the 4 rings on the coaxial plug.

![Close-up frontal view of the pins on the proximal end of the rotator](/doc/img/BeanConnectorsRotator.png)

Naturally, the bean plug on the wire's side has a pin allocation mirroring that of the 3-pin groups on the rotator.

![Functions of the pins on the wire's bean connector](/doc/img/BeanConnectorsWire.png)

### Layout on the perimeter

On the OttoBock rotators, the pin groups are laid out symmetrically, which does not help to distinguish "up" from "down". To disambiguate this, numbers should be printed next to each group, as shown in this schematic:

![Frontal view of the proximal end of an OttoBock rotator](/doc/img/BeanConnectorsPerimeterA.png)

On RSL Steeper rotators, the proximal end only includes 4 groupes, also laid out symmetrically. If no printed numbering is visible, it may be necessary to use a multimeter to identify the groups corresponding to the different EMG channels.

![Frontal view of the proximal end of an RSL rotator](/doc/img/BeanConnectorsPerimeterB.png)
