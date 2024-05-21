# Wiring of the drill prototype's collector

## Motors

The motors present in this prototype are two DC motors (model JGY-370), each fitted with a worm gear transmission and an encoder. They are positioned so that their rotation axes are orthogonal, in order to perform pan and tilt motions with the drill bit. For each motor, a 6-wire strip is used to connect both the motor and its encoder. The wires' functions are color-coded:

* White - Motor power supply
* Blue - Encoder power supply (+)
* Green - Encoder signal (+)
* Yellow - Encoder signal (-)
* Black - Encoder power supply (-)
* Red - Motor power supply

Unlike with other functions, the motor power supply's polarity (white and red wire) is invertible. However, it is recommended to chose the polarity so that the motor's direction of rotation corresponds with the encoder's direction of measure. Here, the red cable of the pan motor is wired to the M1A screw terminal while that of the tilt motor is wired to the M2B screw terminal.

## RoboClaw

The RoboClaw (model V5C) board's wiring relies on two groups of connections:

* At the bottom, 25 pins, among which 11 are used on this prototype
  * 3 for serial communication with the RPi board
  * 6 for receiving encoder signals
  * 2 for stop switches
* At the top, a 6-slot screw terminal block
  * 4 for powering both motors
  * 2 for powering the RoboClaw itself

*See wiring schematics below*

## Multi-wire cables

In total, 6 + 4 + 2 = 12 wires are required to connect both motors with the RoboClaw board. These 12 wires are distributed between two multi-wire cables:

* 8-wire cable
  * On one side, 2-by-1 SL crimp housings for plugging onto the RoboClaw board's pins.
  * On the other, two Molex Mini Spox female connectors, with 6 and 2 contacts
* 4-wire cable
  * On one side, nude wire for inserting in the screw terminals
  * On the other, one Molex female connector with 4 contacts

## Collector board

The collector board is a small piece of matrix-grid prototyping board whose role is to make wiring easier. It does not comprise any passive nor active component, and only acts as a routing device, thanks to parallel circuit lines and 9 short wires soldered from one hole to another. The wiring with other devices relies on three groups of connections:

* To the left, toward motors and encoders
  * 2 horizontal Molex male connectors with 6 contacts
  * The bottom one plugged to the pan motor's wire strip
  * The top one plugged to the tilt motor's wire strip
* To the right, toward the RoboClaw board
  * 2 horizontal Molex male connectors
  * The 6-contact connector plugged to the 8-wire cable
  * The 4-contact connector plugged to the 4-wire cable
* On the top surface, toward stop switches
  * 3 Molex male connectors with 2 contacts
  * The right one plugged to the pan joint's switches
  * The left one plugged to the tilt joint's switches

## Wiring chematics

These figures indicate the wire colors as they are visible in the current wiring (May '24). The light gray spots correspond to white wires, whereas the dark gray spots correspond to black wires. The spots with two triangular halves of different colors correspond to two-tone wires (black-red and black-white).

### RoboClaw

![Wiring on the RoboClaw](/doc/img/DrillRcWiring.png)

### Collecteur

![Wiring of the collector board](/doc/img/DrillWiring.png)
