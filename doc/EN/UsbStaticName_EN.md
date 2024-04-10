# Associating a static name with a USB component

## Principle

Among the components used by our prototypes, several ones are connected on USB to the RPi board, whether it be through a cable or a Bluetooth dongle. By default, the system operated by the board attributes them names, which may depend on the order in which they were connected, and may vary from one start-up to another, even in identical conditions. Yet, it is necessary that the program SAM can distinguish these components from one another and always find them under the same name. Additionally, it is useful to be able to identify them with names that are more explicit than those attributed by default by the system. This is possible by associating them with static names, that is to say: names that will remain constant regardless of the connection or initialization order.

In the disk image pre-configured for our prototypes, there already exist several static names, defined for the external inertial measurement units (x-IMU and ngIMU), the Bluetooth dongles for wireless communication with the Myo armband and Taska hand, as well as the USB-serial FTDI interface with the TouchBionics hands. This tutorial details the process to add new static names to new components. It will rely on the case of the Taska dongle as an example, given that this process can be applied to any USB-connected device.

**N.B.** All the commands that are mentioned must be run **on the system operated by the RPi board** through a SSH connection.

## Identifying the component among USB devices

The command `lsusb` lists all devices detected on the board's USB ports. By running it once before and once after inserting the dongle, it is possible to identify it among the devices:

```sh
# Before
Bus 001 Device 001: ID 1d6b:0002
Bus 001 Device 003: ID 0424:2514
Bus 001 Device 002: ID 0424:2514
Bus 001 Device 004: ID 0424:7800

# After
Bus 001 Device 005: ID 2458:0001
Bus 001 Device 001: ID 1d6b:0002
Bus 001 Device 003: ID 0424:2514
Bus 001 Device 002: ID 0424:2514
Bus 001 Device 004: ID 0424:7800
```

The line that appeared after inserting the dongle is broken down in this way:

  * `Bus 001` - The USB bus integrated to the RPi board, to which are associated the four available ports.
  * `Device 005`  - Number attributed to the component during its initialization. Numbers 1 to 4 are never available and correspond to internal components.
  * `ID 2458:` - *Vendor ID* corresponding to the manufacturer.
  * `0001` - *Product ID* corresponding to the component.

These details can also be found by running the command `dmesg | grep usb`, which filters the system log messages to only display those including the keyword `usb`. In the last lines of this command's output, one can read the attributes of the USB component that was initialized the most recently, following this format:

```sh
[  834.126169] usb 1-1.2: new full-speed USB device number 5 using dwc_otg
[  834.273719] usb 1-1.2: New USB device found, idVendor=2458, idProduct=0001, bcdDevice= 0.01
[  834.273734] usb 1-1.2: New USB device strings: Mfr=1, Product=2, SerialNumber=3
[  834.273741] usb 1-1.2: Product: Low Energy Dongle
[  834.273746] usb 1-1.2: Manufacturer: Bluegiga
[  834.273750] usb 1-1.2: SerialNumber: 1
```

The first line confirms the number of the port hosting the dongle. The second line confirms the vendor and product IDs previously identified. The third and last lines include different serial numbers, which is ambiguous at this stage. Finally, each line's header containes a timestamp of the message and the component number attributed by the kernel: `usb 1-1.2`.

In the same way as before, running the command `ls /dev/` once before and once after inserting the dongle makes it possible to identify under which name it appears, among the (many) internal and external devices detected by the board. During the inital configuration of a new RPi board, the dongle should appear as `ttyACM0` if it is the only USB device to be plugged. Knowing this name, it is possible to get the complete list of attributes of the corresponding components, as well as the parent components, with the command `udevadm info --name=/dev/ttyACM0 --attribute-walk`. Among these parents, let's focus on the one identified by the same number as in the system log messages:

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

Copied ere are only the lines that are relevant to this tutorial. One can find in them the manufacturer's name, product and vendor IDs, as well as the serial number (which seems to be 1 instead of 3). From these attributes, the system can figure out if the component appearing as `ttyACM0` is indeed a Taska dongle or another device. It has been observed that all the Taska dongles we own appear with the same serial number. It does not pose an issue here, as only a single dongle is plugged at a time. The attribute `devpath` identifies the physical port on which the component is plugged. This can be useful to distinguish several copies of the same component with the same serial number, always plugged on the same ports.

## Creating a symbolic link

As long as a component can be uniquely identified by its attributes, it is possible to always attribute the same name to it (for instance, `/dev/taska` for the dongle). Hence the term **static name**: the name remains constant even if the component is unplugged-replugged, or other components were plugged before. This is achieved by creating a symbolic link pointing, from the static name, to the component identified by a given set of attributes. To create such a link, one needs to configure *udev*, Linux's device manager, by creating a custom rule. This rule must be written in the file`/etc/udev/rules.d/98-sam.rules` of the system operated by the RPi board. In the pre-configured disk image, this file contains 8 rules, which offer examples of the syntax to follow:

```sh
SUBSYSTEM=="tty", ATTRS{idVendor}=="2458", ATTRS{idProduct}=="0001", ATTRS{serial}=="1", ATTRS{devpath}=="1.2", SYMLINK+="taska"
```

The rule begins with the condition `SUBSYSTEM=="tty"`, which does not correspond to any of the previously highlighted lines, but is not a confusion with the line `SUBSYSTEMS=="usb"`. In both cases, the rule would be valid, but the resulting behaviors would be different with respect to the timeline of events triggered by the insertion of the dongle. It seems that the former syntax should be favored over the latter (although I could not explain why…). On another hand, the last part of the rule also specifies a value for the attribute `devpath`, meaning that the symbolic link will be created only if the dongle is plugged on a specific port.

Finally, it is worth noting that this symbolic link does not replace the name `/dev/ttyACM0`. It merely provides a reliable and unambiguous path to a given component, whereas the name attributed by default could as well be `ttyACM1` if another component of a similar type was plugged before.

## Testing the symbolic link

The newly written rule is loaded by running the command `udevadm trigger` to spare one's self from restarting *udev* or even rebooting the whole system. When the dongle is inserted, the command `ls -l /dev/taska` allows to check if the symbolic link was created and points to the right component. If everything is OK, the output should look like this:

```sh
lrwxrwxrwx 1 root root 30 Jun 23 13:48 /dev/taska -> ttyACM0
```

The first part indicates the permissions attributed to the static name. The last part confirms the link created between the static name and the component. An additional test can be run with the command `udevadm test -a -p  $(udevadm info -q path -n /dev/taska)`. The output of this command should correspond to the component to which the static name points.
