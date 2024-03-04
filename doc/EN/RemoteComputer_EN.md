# Interact with a remote computer

## SSH connection over the wireless network

Once the RPi board is done booting up, it automatically generates its own wireless local area network. This network can take a few dozen seconds to be detected by other devices, and its name starts with `sam_`, followed by its MAC address. Once a computer is connected to the embedded board's network, it's possible from a terminal, to open a SSH connection with it:

```sh
ssh root@10.0.0.1
```

If a password is required:

`ISIR@xflr6`

This password corresponds to both the wireless network and the user `root` in the prototype's embedded system. If the connection is established, the terminal should display the prompt `#`, indicating that the terminal now accesses the RPi board's shell. At this stage, it is possible to close the SSH connection with the command `exit`. The terminal will then go back to the computer's shell (prompt `$`).

In the event where the connection fails because of an incorrect key or fingerprint, it's probably related to the fact that a previous SSH connection on this address was opened with another embedded board. Indeed, as all prototypes share the same IP address, the SSH utility detects a discrepancy with respect to the previous connection. To solve this issue, remove the previously saved SSH keys associated with this address:

```sh
ssh-keygen -f ".ssh/known_hosts" -R "10.0.0.1"
```

## File transfer

The wireless connection to the RPi board also allows files to be transferred from or to a remote computer, with the command `scp` (meaning "copy over SSH"). In principle, it can be called from the shell of either the remote computer or the embedded system. However, given that it handles file transfers in both directions, there is no interest in calling it from the embedded system's shell through a SSH connection. Here, the point of view will always be on the remote computer's side.

The command `scp` requires two argument: the first one is the source of the file to transfer, the seconde one is its destination. This order of arguments applies to both directions in which the transfer can be done. For the filepaths on the remote computer, it is possible to use either relative expressions (from the shell's current working directory) or absolute expressions (from the filesystem's root). For the filepaths on the embedded system, an absolute expression is required.

To transfer a file from the remote computer to the embedded system:

```sh
scp path/to/transferred/file root@10.0.0.1:/path/to/destination
```

PTo transfer a file from the embedded system to the remote computer:

```sh
scp root@10.0.0.1:/path/to/transferred/file path/to/destination
```

## Starting the program SAM

SAM's executable file is always located in the folder `/opt` at the root of the filesystem. To access it:

```sh
cd /opt
```

Then, from this folder, start the program:

```sh
./sam
```

When the program is starting, several lines are displayed to indicate the attemps to bind the program with various components through sockets on the local address `0.0.0.0`. At the end of the initialization phase, the buzzer should emit a short audio signal, the DEL strip should light up and the main menu should be displayed. The terminal should also display the prompt `>` instead of `#`.

If the component or sub-program that you are looking for is not in the menu even though it should, try exiting and restarting the program SAM. This may be enough to solve the issue (**may** be, but there is no guarantee!). To exit the program SAM from the main menu:

```sh
exit
```

Once SAM is shut down, the prompt `#` should reappear, indicating that the terminal is back to the RPi board. Entering the command `./sam` again restarts the program.

### Navigating the menus

When the program SAM is started on a prototype from a remote computer connected through SSH, it provides a command-line interface relying on menus to give access to the prototype's features. These features take the form of sub-programs, which are one of two types. On one hand, control sub-programs are employed to drive the prototype according to a given control scheme, by running a callback on a loop at a fixed frequency. All sub-programs of this type offer a sub-menu providing *a minima* the commands `start` and `stop`. On another hand, component sub-programs are used to configure and debug the devices connected to the robot, by reading and writing parameters. Sub-programs of this type can have their own sub-menu, or work as simple commands, with or without arguments.

At the root this interface, the main menu appears on the terminal when the initialization phase is finished. It is filled with all the sub-programs that are (expected to be) available on the prototype, depending on the components that were detected and properly loaded during the initialization phase. It is worth noting that the program does not actually detect the component itself, but instead detects the presence of a corresponding interface, such as a RoboClaw board with the correct ID or a DAC…

From a menu, the sub-programs it contains are accessed by typing in the terminal the corresponding code (visible in the menu's left column) then pressing Enter. If the sub-program is a command requiring arguments, these must be written after the sub-program's code and separated with spaces, before pressing Enter. If the sub-program offers a sub-menu, it "opens", that is to say: the list of sub-programs it contains is displayed at the bottom of the terminal. The command `exit` brings back the previous menu, except for the main menu, where it exits the program.

### Connection between the Taska hand and the embedded system

To trigger changes of grip posture from the program SAM, the RPi board sends commands through a Bluetooth connection. Establishing this connection depends on two hardware elements: the Taska dongle must be plugged into the correct USB port of the RPi board, and the Taska hand's Bluetooth antenna must be switched on. When the hand is powered, a blue LED on the back of the hand indicates the antenna's status: if it is off, then the antenna is off and it will be impossible to connect to it through Bluetooth. To toggle the antenna's status, hold for 2-3s the button on the back of the hand that has a hand icon on it.

On another hand, the connection is open during the program's initialization phase: among various lines related to connections with other devices, a line indicating that the hand is connected should be displayed in the terminal, to confirm that the Bluetooth pairing is successful. An interruption of this pairing can happen if the hand or RPi board is powered off (if a battery is removed, for example) or if the hand's Bluetooth antenna is switched off. As a result, when the program SAM is still running, caution is advised in order to avoid accidentally holding the button on the hand…

It also happens (especially with the left hand) that the connection attempt fails during the initialization phase. In this case, the attempt can be repeated from the sub-menu `taska`, accessed from the main menu as long as the dongle was properly detected by the embedded system. From this sub-menu, the command `connect` followed with the argument `0` (right hand) or `1` (left hand) allows to retry the Bluetooth pairing process. Besides, the command `cc` allows to check if the connection is established: it returns `1` if the pairing is OK, `0` otherwise.

## HTML interface

As a complement to the menu-based interface, the interaction between the program SAM and a remote computer can be done through a dedicated HTML interface, developed in JavaScript and accessed from a Web browser. This mode of communication requires the remote computer to be connected to the RPi board's wireless network. It relies on the MQTT protocol, broadcasting messages on the local network following the publish-subscribe system, where messages are associated with topics. In particular, this interface offers a pane with a dynamic and (roughly) simultaneous display of the EMG measurements from electrodes, for example on the Cybathlon prosthesis. To open the MQTT connection between the interface and the program, click on the button "Connect" in the "Home" tab. After a few seconds, if the connection is properly established, the disk-shaped indicator in the top-right corner should turn green. The other tabs' features should then be operational: processor temperature, battery voltage, available actuators, EMG signals…
