# Wrist with two coupled degrees of freedom

## Context

One way to expand the Cybathlon prosthesis's motor capabilities consists in giving it an extra Degree of Freedom (DoF): wrist flexion-extension. In 2021, a first prototype of wrist assembly including prono-supination and flexion-extension was made, and temporarily installed on the prosthesis for testing purposes. This assembly can put in motion each DoF independently. However, its mechanical design notably limits the ranges of possible joint angles. In particular, the wrist cannot go beyond 90° in pronation or supination, which makes it difficult to rotate cups upside down.

In order to overcome this limitation, a new two-DoF wrist assembly was designed and made in 2023-24 by Pablo Nocito. It has the particularity to introduce a mechanical coupling between the DoFs. Indeed, one motor drives simultaneously prono-supination and flexion-extension, whereas the other only drives flexion-extension. As a convention, here these actuators will be referred to as "rotator motor" and "flexor motor" respectively.

## Mechanical design

### Conventions

The reference posture, corresponding to null joint angles, is the following:

  * The hand is vertical, thumb on top (no pronation nor supination)
  * The palm is facing inward and placed along the forearm's axis (no flexion nor extension)

With respect to the wrist's mechanical parts, this posture corresponds to the following state:

  * Vertical flexion-extension axis, with bevel gear on top
  * Hand-mounting ring coaxial to the wrist's cylindrical carter

In this posture, the reference frame is defined by the following convention:

  * X axis horizontal and along the forearm's axis, pointing forward
  * Y axis horizontal and pointing left
  * Z axis vertical and pointing up

For the joints, the resulting directions of rotation are the following:

  * Angular speed about X positive in supination, negative in pronation
  * Angular speed about Z positive in flexion, negative in extension

### Actuation and transmission

This two-DoF wrist assembly is actuated by two direct current Maxon motors powered in 12V (models DCX16L EB SL for the rotator motor and DCX16S EB SL for the flexor motor). Each motor is fitted with a gearhead GPX16HP and an incremental encoder ENX16 EASY with a 4096-step resolution. With respect to rotation sequences, the assembly performs prono-supination first (about X), then flexion-extension next (about Z).

The output axle of the rotator motor's gearhead is fitted with a spur gear driving an internal gear, coaxial to X. This internal gear allows a continuous rotation in prono-supination (*i.e.* without angular limits), and also rotates the flexion-extension axle.

The output axle of the flexor motor's gearhead is fitted with a spur gear driving a secondary axle coaxial to X and going through the internal gear. At its distal end, this axle drives a set of two bevel gears coupling the flexor motor's rotation with the flexion-extension axle (about Z).

If the rotator motor is in motion while the flexor motor is not, the internal gear moves relatively to the secondary axle, on which the first bevel gear is mounted. At the same time, the flexion-extension axle, on which the second bevel gear is mounted perpendicularly to the secondary axle, is linked to the internal gear. As a result, the motion of the internal gear produces a rotation of the second bevel gear around the first, that is to say: a flexion-extension motion. With respect to directions of rotation, supination is coupled with flexion, whereas pronation is coupled with extension.

### Reduction

*N.B.: The numerical ratios reported here are expressed in absolute value and as reduction ratios (input revolutions on the right, output revolutions on the left)*

The ratio of the rotator motor's gearhead is 5175:247, whereas that of the spur gear on the internal gear is 8:1. The ratio of the flexor motor's gearhead is 300564:1300 and that of the spur gear transmission to the secondary axle is 35:31, whereas the bevel gear set has a unitary ratio.

Due to this unitary ratio, the mechanical coupling between the two DoFs has a unitary ratio. This means that a quarter-turn rotation about the prono-supination axis leads to a quarter-turn rotation about the flexion-extension axis.

### Uncoupling the actuation

This wrist assembly can perform a pure prono-supination motion, that is to say: uncoupled from flexion-extension, by driving both motors simultaneously at appropriate angular speeds. For instance, the flexor motor's rotation can be set to produce a flexion that exactly cancels the extension motion induced by the rotator motor when it performs a pronation. For this cancellation to happen, the secondary axle's angular speed must equal the opposite of the internal gear's angular speed divided by the coupling ratio.

### Angular limits

[TODO]

## Calibration

[TODO]

## Wiring

### Motors and encoders

It takes 6 wires to connect a motor and its encoder to the RoboClaw board:

  * 2 to power the motor
  * 2 to power the encoder
  * 2 to transmit the encoder's signal

Indeed, only 4 wires are used out of the 10-wire strip fitted to the encoder. Following the numbering convention shown in the picture below, they correspond to these functions:

  * Wire 2: Encoder motor supply (+)
  * Wire 3: Ground
  * Wire 6: "Channel A" signal, should be wired to a EN- pin on the RoboClaw
  * Wire 7: "Channel B" signal, should be wired to a EN+ pin on the RoboClaw

![Numbering convention of the encoder's wire strip](/doc/img/MaxonEncoderWiring.png)

Unlike with other functions, the motor power supply's polarity is invertible. However, it is recommended to chose the polarity so that the motor's direction of rotation corresponds with the encoder's direction of measure (i.e. this measure increases with a `forward()` command. Here, the rotator motor's positive pole is wired to the M1A screw terminal and its encoder's measure increases during a pronation motion. The flexor motor's positive pole is wired to the M2A screw terminal and its encoder's measure increases during a flexion motion.

### Coaxial plug

## Software interface

Within the program SAM, the files implementing the features related to this two-DoF wrist are gathered in the folder `/src/components/internal/actuators/twoDofWrist/`. They are divided in two pairs of source (`.cpp`) and header (`.h`) files, each pair playing a distinct role. The first pair, named `wristActuators`, implements in the namespace `TwoDofWrist` two classes derived from `Actuator` and handling the communication with the RoboClaw board: `Pronosup` and `Flexor`. These classes declare the parameters for the PID controller, angular bounds, gear ratios and encoder resolution. In their own respective scope, each class is agnostic to the other and does not take into account the joints' mechanical coupling. As a result, in the case of the flexor motor, the sole measure from its encoder is not enough to determine the actual angular position of the flexion-extension joint. To be precise, a call to the method `pos()` only returns the value corresponding to the secondary axle's rotation, on which the first bevel gear is mounted. As a safety measure, the classes declared in `wristActuators` also implement overrides for the methods `calibrate()` and `set_velocity_safe()` in order for them to return warning messages instead of putting the actuators in motion. Indeed, as these methods remain accessible from the menu-based interface, it is preferable to disable them, so that no hazard can result from a motor command that does not handle joint coupling.

The second pair of files, named `wristcontroller`, implements the class `TwoDofWristController` which plays the role of high-level controller and implicitly handles the joint coupling. This class derived from `ThreadedLoop` takes as attributes two pointers referencing an instance of `Pronosup` and an instance of `Flexor`. It offers several methods allowing the simultaneous motion of both actuators, whether in open or closed loop. In particular, one of these methods takes as arguments the desired *joint* angular velocities, and determines (then transmits) the corresponding *motor* commands from the equation of joint coupling.

This controller also performs two functions related to angular limits, given that the `Flexor` object has no access to the rotation induced by the rotator motor's activity:

  * Before sending motor commands, check their compatibility with current angular positions
  * During a motion, stop the rotation of a joint whenever it reaches an angular limit

### Initialisation

In the same way as with other actuators, the creation of the objects related to this two-DoF wrist takes place during the program's initialisation, in the file `sam.cpp`. Within SAM's software architecture, an instance of `Joints` acts as a container for all available actuators. In its constructor, an instance of each of the two classes from `wristActuators` is created if a RoboClaw is detected at the corresponding address. The container's attribute `wrist_pronation` references the instance of `Pronosup` whereas its attribute `wrist_flexion` references the instance of `Flexor`. The initialisation carries on with the creation of an instance of `TwoDofWristController`, by passing to its constructor the instances of `Pronosup` and `Flexor` that were just created. This object is also referenced in this container, by an attribute named `twoDofWrist`.

### Directions of rotation

In the scope of the controller, the attributes and arguments corresponding to angular positions and velocities express, by convention, *joint*-based quantities following the directions of rotation defined by the reference frame (described in section *Conventions*). The attributes `pronEncPos_` and `flexEncPos_`, however, express the raw measurements provided by the encoders. Given their own directions of rotation (described in section *Wiring*), it appears that the angular orientation of the prono-supination joint is opposite to that of the rotator motor's encoder. As a result, the value of the attribute `pronosupVel_` must be opposite to that of the argument provided to the method `pronosup_->set_velocity()`. Besides, a motor command sent with `pronosup_->forward()` produces a pronation motion, that is to say: a negative angular velocity. This orientation opposition is handled in the methods `setVelocities()`, `setFeedForward()` and `updateJointPos()`.

### Keeping joints still

Whether it be in open or closed loop, the RoboClaw translates any null velocity command by releasing the mechanical effort exerted by the actuator. However, unlike in the case of a prosthetic wrist rotator, the transmission at work here is reversible. Therefore, if a load is applied to the wrist (even just the weight of the prosthetic hand or the object it holds) while its motors are not exerting any effort, its joints may move despite the absence of motor commands. In order to prevent these undesired motions, the motors must stay stiff to keep the joints still. Such a behavior, implemented by the method `stopHere()`, can be obtained by sending a motor command for a near-zero velocity (0.01 °/s). However, due to the mechanical play at different stages of the transmission, the flexion-extension joint can still swing a little while the motors are stiff.

### Loop and background thread

At any time where at least one motor is active, the controller checks if an angular limit is reached, thanks to a loop running in the background in a dedicated thread. At each loop cycle (at 10Hz), the actual joint angles are computed from the measurements of both encoders. If a joint reaches or goes beyond its angular limit, the motors' velocities are updated so that this joint's velocity becomes zero.

However, as long as this loop is active, the background thread running it holds the exclusive ownership of the serial port managing the communication with the RoboClaw, in order to continuously compute the joint angles. A consequence of this situation is that no interaction with the RoboClaw is allowed outside of the loop, whether it be for reading encoder measurements or sending motor commands. To make such interactions possible, the loop first needs to be stopped, and the background thread must join the main thread.

Several cases need to be handled:

  * Updating motor velocities when an angular limit is reached: the method `setVelocities()` is called from the loop itself, so no need to stop it
  * Sending motor commands or reading encoder measurements from an external sub-program or the menu
    * If the loop is already active, it must be stopped and the threads must join
    * If the loop is inactive, it is enough to check that the threads are joined

### A type-related edge effect

*[Optional reading]*

In order to avoid any ambiguity when driving the prosthesis, the `Joints`-type controller only admits a single attribut per DoF. In the case of joints operated by different actuators depending on the prototype, this behavior is made possible by the polymorphism of the type `Actuator`. For instance, three devices exist to operate elbow flexion-extension, each with its own class to interface it with a RoboClaw: `CustomElbow`, `ElbowCybathlon` and `HosmerElbow`. As all these classes derive from `Actuator`, the container's attribute `elbow_flexion` is a pointer to an `Actuator` object, which can reference an instance of any of these three classes.

Before the integration of the software components related to this new two-DoF wrist (05/24), the attributes `wrist_pronation` and `wrist_flexion` in the class `Joints` were declared as `unique_ptr<Actuator>`. However, this variety of pointer would not allow the instances of `Pronosup` and `Flexor` to be referenced simultaneously in the container of type `Joints` and the instance of `TwoDofWristController`. To overcome this limit, it was decided to change the type of these attributes, now declared as `shared_ptr<Actuator>`.

This type change generated a notable edge effect related to the calls to function `check_ptr()` in the constructors for the control sub-programs. The role of these calls is to check the availability of the components required by these sub-programs, in order to exclude those that would not work because of missing components. Usually, all the involved components (actuators, sensors, interaction with users) were listed as the arguments of a single call to `check_ptr()`. However, such a call is valid only if all the arguments are pointers of the same variety (either `unique_ptr` or `shared_ptr` but not a mix of both). As a result, it was necessary to change the constructors of (almost) all sub-programs requiring one wrist joint or the other, in order to split the components check into two calls to `check_ptr()`, one for each pointer variety. For instance, in `optiCCC.cpp` :

```cpp
if (!(check_ptr(robot_->joints.wrist_pronation) &&  // Argument shared_ptr
      check_ptr(robot_->joints.wrist_flexion,       // Arguments unique_ptr
                robot_->sensors.optitrack))) {
        throw std::runtime_error("Opti CCC is missing components");
    }
```
