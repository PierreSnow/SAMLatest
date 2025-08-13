# Automatically start SAM

## Run a script after the RPi has booted

It is possible to add a step to the booting sequence of the Raspbian system operated by the RPi board. This step, which is automatically triggered after the OS has booted ("post-boot"), takes the form of a script located in the `/etc/init.d/` folder of the RPi's filesystem. It already contains several other scripts that are similarly executed at the end of the booting sequence. The name of the file to add must start with `S` followed by a two-digit number (greater than 50 to avoid "collisions" related to execution priority). For instance : `S99sam`. It is a shell script but the filename must not end with `.sh`.

Similarly to how VSCode deploys the `sam` executable file on a prototype, copying this script from the computer to the RPi board is done through a WiFi connection with the command:

```sh
scp S99sam root@10.0.0.1:/etc/init.d
```

Once the file is copied, its permissions need to be extended in order to allow its execution. Whereas the previous command was executed on the computer, this one must be executed on the RPi through an SSH connection:

```sh
chmod a+x /etc/init.d/S99sam
```

`a+x` means that for all users (`a`), the permission to execute (`x`) is added (`+`) to previous permissions.

The main goal of this script is to call SAM **each time** the RPi board is switched on. In this context, SAM starts running in the background, instead of being bound to a terminal window managing textuel inputs and outputs. However, it is not appropriate that SAM keeps running indefinitely each time the RPi is switched on! Indeed, even if it does not prevent users to open SSH connections with the RPi, a SAM instance running in the background "locks" access to the prototype's components. Additionally, without a command-line interface, it is much less convenient to (gracefully) stop this background process.

Therefore, we need a way to **selectively inhibit** this execution, that is to say: allow a SAM instance starting in the background to stop itself when it is necessary. It is also required that this inhibition mechanism does not prevent the program for operating normally when it is called from an SSH connection with the command `./sam`. In order to satisfy these requirements, the solution to automatically start SAM relies on three features described in the following sections.

## Adding an argument to identify the call's origin

In the first place, in order for SAM to distinguish "post-boot" calls and calls from a terminal, the script provides the argument "99":

```sh
/opt/sam 99
```

This argument value was arbitrarily chosen, primarily so that accidentally typing it would be unlikely. Within SAM's `main()`, the command-line arguments are processed, after memory allocation and before the `SAManager` object is instanciated. This processing takes into account both the number and the content of the command-line arguments to identify if the program was called from the "post-boot" script. The boolean variable `calledPostBoot`, expressing the result of this identification process, is true if and only if the program was called with **exactly** one argument, whose first two characters are `99`. Obviously, it is easy to "trick" this process, for testing purposes for instance, by calling the program from a terminal with the command:

```sh
./sam 99
```

## Checking the state of a switch to confirm the automatic start

Secondly, in order for a user to indicate, **without being connected to the RPi**, if SAM's automatic start must be inhibited, the program check the state of a physical switch. This is achieved by reading the state of a `GPIO` object bound to the relevant port (see [Connection table](PinSummaryTable_EN.md)). In particular, this method give access to the states of all 8 DIP switches (also called _jumper switches_) mounted on the shield's top surface. It is worth noting that, because of the GPIO ports' "pull-up" behavior, the OFF state of the switch corresponds to the HIGH state of the port when it is read by SAM. In order for this state check to take place during the program's initialization sequence (first part of the method `SAManager.run()`), it is required that the robot's components are already instanciated (`_robot = std::make_shared<SAM::Components>();`). Therefore, it is always necessary to wait at least a dozen seconds after switching the RPi on, before SAM can determine if it needs to stop itself or keep running.

## Checking the state of a switch to start a sub-program after SAM is initialized

In the case where SAM was automatically called, it is running in the background, without SSH link to a remote computer. As a result, it is not possible to send it the (text) commands that activate a sub-program and start a control loop. In the same way as with "post-boot" calls, the program needs to be able to automatically activate and start a sub-program ("autostart"). The method `autostartItem()`, called at the end of SAM's initialization sequence, replaces these commands. However, it can only _attempt_ to start a sub-programm, because depending on the components and devices that were detected during initialization, not all sub-programs will be available in SAM's main menu.

To achieve this, this method takes into account in the first place the origin of the call to SAM. Automatically starting a sub-program is required in the case of a "post-boot" call, but optional if SAM was called through SSH. Then, it checks the state of a switch to confirm if it is actually expected that SAM immediately starts a sub-program. If the "autostart" is confirmed, it goes through a list of sub-programs, ordered by decreasing priority, and starts the first item of the list that is available in the main menu. The "autostart" attempt fails if no sub-program from the list is available in the main menu. Finally, depending on this attempt's issue, this method also determines if SAM should stop itself or keep running.

## Applying this process to the Cybathlon prosthesis

The triggering of these features is related to the states of two DIP switches:

  * Switch #3 : confirm the "post-boot" call
  * Switch #2 : attempt to start a sub-program once SAM is initialized ("autostart")

However, on the Cybathlon prosthesis, physical access to DIP switches is limited because of the outer shell. For the sake of practicality, a single switch, located outside the shell, is used to trigger both features: the two-position toggle switch on the right side of the prosthesis's "wrist band". This switch, which was previously used to toggle the elbow's software lock, is now associated to `btn1`, one of the `GPIO` objects created among the robot's components during initialization.

> **NB :** its label on the wrist may be confusing! When the toggle lever is next to the "COUDE ON" label, the switch is OFF.

It is worth noting that the ability to trigger an "autostart" with `btn1` instead of the DIP switches is not limited to the Cybathlon prosthesis, given that the same program is deployed on all prototypes. Therefore, on the demonstrators for « Fête de la Science », by maintaining the right button pressed while the demonstrator's embedded system is starting, it is possible to "autostart" SAM without disassembling the shell to access the DIP switches.

## Possible cases

| Case  | _Post-boot_        | Switch #3 or `btn1` | Switch #2 or `btn1` | "Autostart" successful | Program's state     | Color          | Output |
|:-----:|:------------------:|:-------------------:|:-------------------:|:----------------------:|:-------------------:|:--------------:|:------:|
| **A** | :x:                | Irrevelant          | OFF                 | N/A                    | Main menu           | :green_heart:  | 0      |
| **B** | :x:                | Irrevelant          | ON                  | :x:                    | Main menu           | :purple_heart: | 3      |
| **C** | :x:                | Irrevelant          | ON                  | :white_check_mark:     | Sub-program started | :blue_heart:   | 2      |
| **D** | :white_check_mark: | OFF                 | Irrevelant          | N/A                    | Stopped             | :heart:        | 1      |
| **E** | :white_check_mark: | ON                  | OFF                 | N/A                    | Stopped             | :yellow_heart: | 1      |
| **F** | :white_check_mark: | ON                  | ON                  | :x:                    | Stopped             | :purple_heart: | 3      |
| **G** | :white_check_mark: | ON                  | ON                  | :white_check_mark:     | Sub-program started | :blue_heart:   | 2      |

The output value returned by SAM when exiting is determined according to the following code:

| Output | Meaning                         | Color(s)               |
|:------:|:-------------------------------:|:----------------------:|
| **0**  | Nominal start                   | :green_heart:          |
| **1**  | Aborted start                   | :heart: :yellow_heart: |
| **2**  | "Autostart" successful          | :blue_heart:           |
| **3**  | "Autostart" expected but failed | :purple_heart:         |

## Attempting to restart SAM after a failed "autostart"

On certain prototypes, an attempt to "autostart" may fail because some components are not correctly detected when SAM starts for the first time after power up. In particular, on the prototype equipped with the Hosmer elbow, the wrist rotator is almost never detected when SAM is called for the first time. As a result, in the case of a "post-boot" call, the sub-program `DemoFdS` is unavailable, leading to the "autostart" failing and the program exiting (case F).

Most of the time, in order to solve this component detection issue, it is enough to exit and restart SAM. But manually restarting SAM is impossible without a remote computer connected to the RPi. Therefore, for the automatic start to work despite this issue, the script `S99sam` also deals with restarting SAM when needed. To achieve this, the script is built around a loop that repeats attempts to start SAM. Another attempt is made only if SAM stopped after a failed "autostart" (exit code 3) and the number of attempts is lower than 5. In this way, the script does not make another attempt in the case of an aborted start (exit code 1) and avoids looping indefinitely in the even where the "autostart" attempts systematically fail.

A consequence of this loop structure is that the script stays "active" in the background as long as SAM is running. Indeed, the program must stop before its exit code is caught and processed by the script. Yet, given that the script is executed during the RPi's booting phase, it is theoretically possible that its prolonged execution disrupts the execution of other services required for the OS to run properly. To mitigate this risk, the number 99 in the name of the script gives it the lowest priority level among the files in the folder `/etc/init.d/`, but in theory, there is *no guarantee that this precaution is enough*. Hovewer, to this day (November 2023), no consequence was observed in the operation of the RPi while the script keeps running in the background. It seems that it is still possible to connect to it through SSH and call other programs normally.
