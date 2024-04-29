# LED matrix display

## Principle

For someone unfamiliar with the Cybathlon prosthesis's operation, it is impossible to figure out from observation what myoelectric activities are produced by its wearer, nor what artificial movements result from them. In the context of the competition, the goal is to make these activities more accessible to the public, through dynamic visual elements. To this end, a LED matrix was installed on the prosthesis's forearm, to display the instantaneous EMG measurements with vertical gauges.

## Hardware

This LED matrix is made with addressable LED strips (model APA102) placed in a zigzag layout and glued to a rectangular piece of bike inner tube, to make manipulation easier. The ends of consecutive strips are connected with hand-soldered wires in order to form a single chain of LEDs. Because of spatial constraints on the forearm's upper shell, the number of lines was set to 4, each line being made out of a LED strip. The number of columns is equal to the number of EMG channels, being 8.

Due to the zigzag layout and matrix dimensions (4 rows so 3 U-turns), both of the LED chain's ends are located on the same side of the matrix. To make it easier to fit the wires inside the forearm structure, the matrix is fixed on the forearm with these ends on the elbow's side.

## Wiring

Given that diodes are polarized components, the LED chain has an orientation. It is indicated by the arrows printed next to each LED, symbolizing the direction of the signal. The end toward the arrows' base corresponds to the signal's "way in" and must be connected to the SPI port on the RPi board. Similarly as with the LED bracelet, the wiring is done with a 4-wire colored flat cable ending with a 5-pin Molex Mini Spox female connector. The opposite end, toward the arrows' tip, corresponds to the signal's "way out", and should be connected only in the case where the bracelet's LEDs are added to the chain. To achieve this, this end is soldered to another 4-wire flat cable ending with a 5-pin Molex male connector. In this way, the "way out" of the matrix can be connected to the "way in" of the bracelet, thus forming a single 42-LED chain.

The wire color code is:

| Function        | Color  | Alternative color |
|:---------------:|:------:|:-----------------:|
| Ground (*GND*)  | Green  | Black             |
| Data (*DI/DO*)  | Yellow | White             |
| Clock (*CI/CO*) | Orange | Grey              |
| Power (*5V*)    | Red    | Pink              |

On the RPi board's side, the wiring on the Molex connector requires to cross two wires, as shown in this picture:

![Wiring of a LED strip to a 5-pin Molex connector](/doc/img/LedStripWiring.png)

## Addressing

Each of the 32 LEDs in the matrix is associated to an address, which corresponds to its position along the chain (starting at 0). When the matrix is placed on the forearm with the flat cable near the elbow, the first LED in the chain is located in the bottom left corner (lateral external face of the forearm) whereas the last LED (excluding the bracelet) is located in the top left corner (upper face of the forearm). The following table indicates each LED's address in this configuration:

```
Out <- 31 30 29 28 27 26 25 24 <
     > 16 17 18 19 20 21 22 23 ^
     ^ 15 14 13 12 11 10 9  8  <
In  -> 0  1  2  3  4  5  6  7  ^
```

## Display

Each of the matrix's 8 columns is associated with one of the 8 electrodes, and display as a gauge the muscular activity measured by the electrode. This gauge comprises 5 levels (from 0 to 4) following a relative scale proportional to the threshold defined for this electrode. Each level from 0 to 3 corresponds to a quarter of the range from 0 to the threshold, whereas level 4 corresponds to values above the threshold:

```
gaugeLevel = min(4, (4 * emgValue) / emgThreshold);
```

On a given column, LEDs light up from the bottom up and with the same color, to make it easier to identify the corresponding electrode. To this end, the table of addresses is used to identify which LEDs to light up, and with what color, depending on the levels of the 8 gauges.
