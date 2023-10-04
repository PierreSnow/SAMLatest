# How to automatically start a sub-program

In order to use prototypes as stand-alone systems, an "autostart" feature was added to SAM. In this way, the program (and an appropriate sub-program) can be started without the need to connect a PC through SSH and manually run commands.

## Run a script on system start-up

Once it is done booting, the embedded Raspbian system operated by the RPi board automatically carries out an initialization sequence ("post-boot"). It is possible to add a step to that sequence, in the form of a shell script. This script must be placed in the folder `/etc/init.d/` of the file system, where several other scripts should already be located. The added file's name must start with an `S`, followed by a two-digit number (larger than 50 in order to avoid "collisions" related to execution order and priority). Even though it is a shell script, the filename should not end with `.sh`. For instance: `S99sam`.

In the same way VSCode deploys the executable file `sam` from a PC to the embedded system, the shell script is copied over a WiFi connexion with this command (to run on the PC):

```sh
scp S99sam root@10.0.0.1:/etc/init.d
```

Once the file is copied, it is also required to give users permission to run it as a script. Whereas the previous step was done by running a command on the PC, this step is done by running a command on the embedded system through SSH:

```sh
chmod a+x /etc/init.d/S99sam
```

`a+x` means that for all (`a`) users, the permission to run the file (`x`) is added (`+`) to the existing permissions.

At this point, this script is run **every time** the prototype's RPi board is switched on. Its primary goal is to call SAM to run as a background task, instead of being bound to a terminal providing console-line inputs and outputs. However, it is not advisable to keep SAM running indefinitely every time a prototype is switched on! Indeed, even though it does not prevent a remote PC from connecting to the embedded system through SSH, an instance of SAM running in the background locks the access to most of the prototype's components and peripheral devices. Besides, without command-line interface, it is much harder to (gracefully) exit a background instance of SAM.

Therefore, it is required to implement a way to **selectively inhibit** the execution of SAM, that is to say: allow a background instance of SAM to exit by itself when necessary. It is also required that this inhibition mechanism does not prevent the program from running properly when it is called through an SSH connection with `./sam`. To meet these needs, the autostart process relies on three features that are described in the following sections.

## Add an argument to identify the origin of the call

Firstly, in order for SAM to distinguish "post-boot" calls and calls from a terminal, the script calls it with the command-line argument "99":

```sh
/opt/sam 99
```

This argument value was picked arbitrarily, first of all so that an accidental input is unlikely. Within the program SAM, the command-line arguments are processed in the `main()`, after memory allocation and before the `SAManager` object is instanciated. This processing takes into account both the amount and content of the arguments to identify if the program was called from the "post-boot" script. The boolean variable `calledPostBoot`, indicating the result of this identification, is true if and only if the program is called with *exactly* one parameter starting with the two characters `99`. Obviously it is easy to "trick" this identification, for testing purposes for instance, by calling the program from a terminal with the command `./sam 99`.

## Check a switch to confirm the call

Secondly, in order for a user to be able to indicate, **without being connected to the embedded system**, whether the post-boot call should be inhibited, the program checks the state of a physical switch. This is done by reading the state of a `GPIO` object bound to the appropriate pin. In particular, this method gives access to the states of all 8 DIP switches that are mounted on the shield. It is worth noting that, because of the pull-up behavior of GPIO ports, a switch in position OFF corresponds to the logical state HIGH being read by the program. In order for a switch's state to be read during the program's initialization phase (first part of the `SAManager::run()` method), it is required that the prototype's components are already instanciated:

```cpp
_robot = std::make_shared<SAM::Components>();
```

As a result, it is always necessary to wait at least fifteen seconds after powering up the RPi board, until the program can determine if it should stop by itself or keep running.

## Check a switch to autostart a sub-program

Finally, in the case where SAM was automatically called "post-boot", it is running in the background, without any interface or link to a remote PC. As a result, it is not possible to send it the (text) commands that activate a sub-program and trigger the start of a control loop. Following on the previous section, the program needs a way to automatically start a sub-program ("autostart"). The method `SAManager::autostartItem()`, called at the end of the initialization phase, replaces these manual commands.

However, it can only *attempt* to start a sub-program. Indeed, the available sub-programs depend on the components that are detected and loaded during initialization. In the firts place, this method takes into account the origin of the call: autostarting a sub-program is necessary in the case of a post-boot call, optional otherwise. Then, it checks the state of a physical switch to confirm that an autostart is actually expected. If the autostart is confirmed, it goes through a list of sub-programs, ordered by decreasing priority, and activates the first in the list that is available in the main menu. The autostart attempt fails if no sub-program on the list is available. Finally, depending on the outcome of this attempt, the method determines if SAM must stop by itself or keep running.
