# Mesures d'orientation d'un prototype

Whether it be for an experimental protocol or a control scheme (*e.g.* CCC), there are several ways to measure orientations on a prototype, with embedded or external devices. The orientation measurements are usually done at forearm level, and are performed by an inertial measurement unit (IMU) or an optical tracking device (OptiTrack). The IMU we employ are either integrated to the embedded electronics or connected through USB to the RPi board. The 4-DoF prototype previously employed an external sensor x-IMU, attached at the end of the forearm's shell with Velcro tape and connected through USB to the RPi board. Then, since version 0.76, the shield includes a BNO055, a sensor capable of operating as an IMU. This miniature component is surface-mounted, on the bottom face of the shield. It offers the advantages of being very compact and not requiring additional connectors nor electronic boards.

## Modeling

The following reference posture corresponds to joint angles at 0:

  * horizontal forearm
  * vertical hand (neither pronate nor supine)
  * palm facing inside, along the forearm's axis (wrist neither flexed nor extended)

In this posture, the reference frame is defined by the following convention:

  * X axis horizontal and along the forearm's axis, pointing forward
  * Y axis horizontal and pointing left
  * Z axis vertical and pointing up

When operating the CCC, the wrist joint is modeled as a sequence of rotations (from 1 to 3 depending on the prototype) about the axes of the reference frame, applied in the following order: prono-supination (X), flexion-extension (Z) and radial-ulnar deviation (Y). The corresponding joint angles are note θ, φ et ψ, respectively. Based on this convention, θ is positive in supination, φ is positive in flexion and ψ is positive in ulnar deviation.

**N.B. :** The demonstrating prototypes designed for Fête de la Science are an exception to this convention. Indeed, because of the internal layout of components, their RPi board is placed "backwards" with respect to its usual orientation on other prototypes. As a result, for these prototypes, the X and Y axes of the reference frame are opposite to those of the convention.

## Behavior of the x-IMU sensor

The internal frame of this sensor is illustrated on its case's upper face. When powered up, the sensor automatically resets its origin frame as its orientation at the time of initialization. However, for a reason that I am missing, the orientation measured provided by the sensor does not express its current orientation with respect to its origin frame, but the inverse (the origin frame with respect to its current orientation). In order not to disturb the operation of previous sub-programs employing this sensor, I opted for not modifying the driver corresponding to the sensor. Instead, I simply apply a conjugating to the quaternion it provides, before passing it to the control law.

## Configuring the BNO055 sensor

During its initialization (handled by the corresponding driver), the sensor is configured to operated in mode "IMU", which provides orientation measurements through sensor fusion of the accelerometer and gyroscope's outputs, while the magnetometer remains inactive. The sensor is also set to rely on an external clock, also surface-mounted on the shield. The original axes of its internal frame can be identified thanks to the dot engraved on its top surface:

![Original axes of the sensor's internal frame](/doc/img/OriginalReferenceBNO.png)

Given the way the RPi board is typically mounted on a prototype (USB ports facing toward the elbow), these original axes end up in this orientation:

![Reference frames on a prototype with the sensor](/doc/img/ProtoReferenceBNO_FR.png)

In order to transform this internal frame so that it corresponds to the reference frame, the sensor's configuration provides two parameters. Firstly, the axes layout is set with a sequence of three pairs of bits, each corresponding to one of the internal frame's axes. The pair's position in the sequence corresponds to the original axis in the internal frame: Z - Y - X, from most significant to least significant. The pair's value corresponds to the axis replacing the original one: `00` for X, `01` for Y, `10` for Z. The default value keeps the original axes layout: `0b1000100 = 0x24 = 36`.

Secondly, the axes's signs are set with a sequence of three bits, each corresponding to one of the internal frame's axes. The bit's position in the sequence corresponds to the axis in the internal frame: X - Y - Z, from most significant to least significant. The bit's value corresponds to the sign to apply: 1 for negative sign, 0 for positive sign. The default value keeps positive signs for all three axes: `0b000 = 0x0 = 0`.

Here, it is adequate to apply negative signes to the Y and Z axes, without changing the axes layout. The values of the corresponding settings are `0b011 = 0x03 = 3` for the signs and `0b100100 = 0x24 = 36` for the layout.

**N.B. :** With the demonstrating prototypes for Fête de la Science, whose reference frame is non-conventional, it was decided to adapt the corresponding control sub-program instead of modifying the sensor's configuration. Indeed, given that the CCC mode on these prototypes only involves a single DoF (rotation about X), just changing the sign of the motor command is enough for the control scheme to operate properly.

## Configuring a rigid body

In the case where the orientation measurements are provided by an OptiTrack setup, the object to which the measurements are bound is a rigid body. On the Motive software suite, this type of object is defined with at least three reflective markers who keep the same positions relative to each other, throughout the motion. Here, we use a small support made of plastique, to which three or four spherical markers are screwed. Attaching the support to a prototype or a participant's body is typically done with Velcro tape.

In the same way as with an IMU, each rigid body embarks its own internal frame, which must be configured before starting the control loop. This configuration is done by resetting this frame, an operation performed on Motive from the contextual menu (right click on the rigid body > "Reset Pivot"). This action transforms the object's internal frame so that it matches the orientation of the OptiTrack scene's origin frame.

![Resetting a rigid body's internal frame](/doc/img/ResetReferenceRB.png)

*Before and after resetting the internal frame*

When a rigid body's orientation is transmitted to a prototype through the data streaming utility NatNet (see [here](/doc/en/StreamOptitrack_EN.md)), another setting comes into play in addition to this internal frame configuration. Indeed, the orientation measurement received by the prototype depends on the setting "Up Axis" If it is set at "Y Up" (default value), the geometric data streamed with NatNet will be expressed following the same conventions and frames as in Motive's interface. If it is set at "Z Up", they will be expressed in a different origin frame, obtained by rotating Motive's origin frame by -90° about X. I recommend using the default setting "Y Up" to avoid confusions related to changes of frame.

In these conditions, once the rigid body is fixed to the prototype, it is easy to check on Motive's 3D view if the internal frame is correctly oriented. Its axes, shown with colored lines crossing at the pivot point, should appear like this:

  * X (red) pointing to the front of the prototype
  * Y (green) pointing to the left of the prototype
  * Z (blue) pointing up

![A rigid body's internal frame](/doc/img/AlignReferenceRB.png)
