# Analog inputs and EMG signals

## Available inputs

The Cybathlon prototype's socket can house up to eight surface electrodes, whose voltage measurements are converted into digital signals by four analog-digital converters (ADC), mounted on the shield's bottom surface and communicating with the RPi board through I2C. Each converter includes four input channels, which allow the embedded system to manage up to sixteen analog inputs. In principle, it should not be challenging to allocate the eight EMG signals among these sixteen available analog inputs. As the converters are numbered from 0 to 3, similarly to their respective channels, we use the shorthand notation "AnCm" to refer to channel `m` on converter `n`.

The shield exposes the sixteen analog inputs with plated through holes located between the DIP switch block and the connector associated with the RoboClaw. The holes are grouped by columns of three (signal-ground-5V). Besides, the channels A0C2 and A0C3 are wired to two holes from the group labeled `EMGs`, near the shield's top edge.

![Analog inputs on the shield](/doc/img/AnalogInputsShield.png)

In order to wire the cables carrying the EMG signals, these holes accept male Molex Mini Spox three-pin connectors, mounted on the shield's top surface. However, the holes' lateral spacing is too small to allow one connector to be mounted on every analog input. In practice, connectors can only be mounted on every other input. On the Cybathlon prototype, eight Molex connectors are mounted on the columns corresponding to the even channels from the four converters.

## Wiring

Between the electrodes and shield, the EMG signals go through a collector, a small board located above the elbow actuator and routing the wires from the various electrodes to those of a single multi-conductor cable. On its top edge, the collector's top face includes two male Molex connectors, with 4 and 6 pins respectively. Two of these pins are connected to the ground and 5V, whereas the other eight carry the EMG signals. On the collector's bottom face, these pins are labeled with numbers from 1 to 8. *In principle*, each electrode should be connected to the pin with the same number.

![Wiring of the collector](/doc/img/CollectorWiring.png)

The multi-conductor cable carries the EMG signals from the collector to the shield, where its wires are spread over the various analog inputs with 7 female Molex connectors. A single four-pin connector wires electrodes 1 and 2 to the shield, on the group labeled `EMGs`. Every other electrode is wired by a three-pin connector on one of the columns in the block labeled `AN IN`.

## Input allocation

Until August 2023, only six EMG signals were operational, allocated to the analog inputs in the following way:

  1. A0C2
  1. A0C3
  1. A2C2
  1. A2C0
  1. A3C2
  1. A3C0

Besides, channel A1C0 was associated with the group of three push-battons on the wrist. The connector on channel A1C2 was also occupied, but only the ground pin was wired, making the analog input available.

Given this allocation, three channels were still available and could easily accommodate additional EMG signals. On one hand, channel A1C2, already wired to a connector whose signal pin was free. On the other hand, channels A0C0 and A0C1, accessible on the shield's top surface. However, the through holes exposing these two channels are side by side, making it necessary to choose a single one on which to mount a connector. For the sake of consistency with the already allocated inputs, A0C0 was favored.

## Optimizing analog input reading

When multiple channels from the same converter are operational, the corresponding signals must be read one by one. In this context, the time for a converter to process a signal is irreducible. To minimize the time needed to read all the signals, the goal is therefore to parallelize as much as possible the processing steps across the four converters. In the configuration with six signals, each converter manages two signals, making it possible to read all the values in only two "salvos". This approach is optimal (or almost) because reading six signals in a single salvo would require six converters instead of four.

However, if channels A0C0 and A1C2 are allocated to two EMG signals in addition to the already allocated channels, the signal reading step becomes sub-optimal. Indeed, ADC1 processes only one signal (on channel 2) whereas ADC0 processes three signals (on channels 0, 2 and 3), which wolud require to read all the signals in three salvos instead of two. A simple solution consists in changing the allocation to balance it across the four converters: channel A0C0 is allocated to reading the wrist buttons' state, while the EMG signals are distributed across the analog inputs in the following way.

  1. A0C2 White
  1. A0C3 Blue
  1. A2C2 Orange
  1. A2C0 Green
  1. A3C2 Black-white
  1. A3C0 Black-red
  1. A1C2 Black-orange
  1. A1C0 Black-green
