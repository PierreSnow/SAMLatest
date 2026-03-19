# Controlling a servomotor with a GPIO pin

## Principle

For most entry-level servomotors (such as those used in scale models), motor commands rely on a pulse width modulation (PWM) signal. The control unit embedded in the servomotor expects a periodical signal taking the shape of a rectangular pulse. The "width" of this pulse (*i.e.* duration for which the signal is at a high state) determines the angular order received by the servomotor. Usually, the pulse width must lie between 500µs and 2500µs in order to correspond to a valid angular order. The conversion of an angular order into a pulse width follows an affine relation, forming a bijection between the range of valid pulse width and the range of valid angular orders.

Conversely, the input signal's period has no influence on the received angular order. For obvious reasons, it remains necessary that this period is longer than the maximum pulse width expected by the servomotor. In practice, it is recommended to use an input signal with a frequency between 50 and 200Hz. To generate this rectangular pulse signal with the RPi board, the program SAM uses a GPIO pin, whose high state corresponds to a 3.3V voltage.

## Wiring

* Common ground between RPi and servomotor
* VCC wired to 3.3V 
  * Either that of the RPi (pin 1 and 17 on the expansion grid)
  * Or that from the Traco
* SIG wired to a GPIO pin, preferably an unused one
  * To find a suitable pin, check the [table](https://gitlab.isir.upmc.fr/team-sam/SAM/-/blob/dev-sebastien/doc/FR/PinSummaryTable_EN.md)
  * The pins corresponding to buttons or DIP 9 to 12 can also be reallocated to make the wiring job easier on the shield

## In the program SAM

In the folder `src/components/internal/actuators/servo/`, files `servo.h` et `servo.cpp` implement three classes available in the namespace `Servo`:

* the abstract class `BaseServo`, implementing attributes and methods related to the conversion between angular position and pulse width
* the class `ServoGPIO`, inheriting from `BaseServo` and `ThreadedLoop`, managing the periodical generation of a rectangular pulse with a background loop and a `GPIO` object
* the class `ServoPWM`, inheriting from `BaseServo`, a non-operational attempt to generate the command signal with the low-level PWM features of the RPi board, available with the `bcm2835` library.

Concerning the latter class, the encountered obstacle is related to the clock for PWM pins, whose frequency cannot (with this hardware and version of the library) be scaled down to a value below 200Hz (see [this example](https://www.airspayce.com/mikem/bcm2835/pwm_8c-example.html) and this [list of values](https://github.com/matthiasbock/bcm2835/blob/master/src/bcm2835.h#L737)). The rest of this document focuses on the use and functioning of the `ServoGPIO` class only.

### Basics

This class uses features from two commonly used classes in the program SAM. On one hand, an object of type `GPIO` (similar to those reading the buttons' states or activating the buzzer) handles the commuting of the GPIO pin wired to the servomotor (*via* the `bcm2835` library). On another hand, the inheritance from the `ThreadedLoop` class allows the execution of a background loop (at 50Hz usually) to repeatedly generate a rectangular pulse. The duration of the delay between commuting from low to high state, then *vice versa*, is set using the embedded system's clock, in accordance with the current angular order. This clock, as well as the execution of the program SAM, are fast enough to allow for a modulation of the pulse width with a resolution at least as good as 10µs.

### Declare and create the object

Two approaches are possible, corresponding to two distinct "schools of thought" while being quite similar from a technical point of view.

#### Option A : declare as robot component

If we consider that the servomotor should be managed like any other actuator of the robot, it is appropriate to declare it as a component in itself, that is to say: available to every control sub-program *via* the attribute `robot_` of type `SAM::Components`.

* In `sam.h`
  * In the dependencies, add `#include "components/internal/actuators/servo/servo.h"`
  * In the public attributes of `SAM::Joints`, declare an object `std::unique_ptr<Servo::ServoGPIO> servo;`
* In `sam.cpp`, in the constructor of the container `SAM::Joints`, create the object with `servo = Components::make_component<Servo::ServoGPIO>("servo", pin, 20.)` where `pin` is the number of the GPIO port to allocate.

Naturally, this declaration in the form of a pointer requires some syntactic adaptation, by using the arrow (*e.g.* `servo->setPosition(0.);`) instead of the point (*e.g.* `servo.setPosition(0.);`).

#### Option B : declare as a control sub-program's attribute

If we consider that the existence of the servomotor is relevant only for a given control sub-program, it is appropriate to declare it as one of its attributes. For example, with a hypothetical sub-program `MyControl`:

* In `myControl.h`
  * In the dependencies, add `#include "components/internal/actuators/servo/servo.h"`
  * In the private attributes, declare an object `Servo::ServoGPIO servo;`
* In `myControl.cpp`, in the constructor of `MyControl`, create the object with `servo = Servo::ServoGPIO(pin, 20.);`

#### Allocation order

Whatever option is chosen to declare and create a `ServoGPIO` object, the main edge effect to which it is exposed is related to the *a posteriori* reallocation of the GPIO port. Indeed, the program SAM does not include any security feature or restriction with respect to the construction of multiple `GPIO` objects associated to the same port. In practice, the `GPIO` object that was created last will have priority (or even exclusivity) to actually interact with the hardware.

In the present case, the initialization sequence of the program has a heavy impact on the allocation order of the GPIO ports:

* Objects related to `SAM::Components`
  * (Sensors)
  * Actuators
  * DIP switches
  * Buttons
  * Buzzers
* Objets related to control sub-programs

As a result, with option A, the object `servo` is declared early in the sequence. And if a not-so-careful developer reuses, in a control sub-program for example, the same GPIO port for a different component, the object `servo` will stop working (even though no visible error is raised).

Conversely, with option B, the object `servo` is declared late in the sequence. It is then critical to remain vigilant when choosing which GPIO port to use, in order not to disrupt the operation of another component.

### Configuring ranges

To take into account the variety of servomotors controlled with PWM, the class provides two methods to set the range of pulse width values, as well as the corresponding range of angular order values. By default, a `ServoGPIO` object is configured for pulse widths ranging from 1000 to 2000µs, associated with angular orders ranging from 0 to 180°. As an example, a configuration for a servomotor expecting pulse widths between 500 and 2500µs, for a range of angular orders centered on 0°:

```cpp
servo.setPulseRange(500, 2500);
servo.setPositionRange(-90., 90.);
```

These range settings determine the affine relation with which an angular order is converted into a pulse width. It is worth noting that the current implementation forbids setting an angular range wider than 180°. But it is an arbitrary restriction that one can easily remove if needed.

### Sending motor commands

In actuality, motor commands are sent continuously by the background loop. As long as the input signal has the same pulse width, the servomotor receives the same angular order; and if it has already reached the ordered angle, it holds still. To change the angular order, the class `ServoGPIO` exposes the method `setPosition()` and then handles the update of the value of attribute `currentPulseWidth_`

```cpp
servo.setPosition(10.);
```

This method's argument must be expressed in degrees. If its value is outside the range of valid angular orders, the closest angular bound is used instead. After a call to this method, the update on the value of `currentPulseWidth_` is transparently passed on by the background loop, which adjusts accordingly the delay between commuting to high state then commuting to low state.
