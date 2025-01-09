# Using a disk image of the embedded system

## Principle

In order to make them easier to deploy and reproduce, all our prototypes are based on the same base software architecture. This architecture comprises the program SAM itself, as well as the operating system embedded on the RPi board. This system is Debian-based and designed specifically for the RPi boards (Raspberry Pi OS, previously Raspbian). Even though it is similar to a desktop OS, this system is not installed by the RPi board itself, but built on a remote computer, in order to pre-configure some of its features. Then, an SD card is flashed with the system files, on which the RPi board can boot when it is switched on.

## Generate a disk image

The embedded system is pre-configured and built with Buildroot, a utility for creating embedded Linux systems. In order to make this utility easier to employ, a configuration environment was created and versioned in the repository [SAM Imager](https://gitlab.isir.upmc.fr/team-sam/sam-imager/-/tree/master?ref_type=heads)). In addition to a folder structure following that of a Buildroot project, this environment includes:

  * configuration files corresponding to the embedded system's usual settings
  * patches applied to the Linux kernel
  * Shell scripts to access the environment's main features (`build.sh` and `pull.sh`)

Once built, the disk image is located at the path `sam-imager/buildroot-build/images/sdcard.img`.

## Flash an SD card with an image

After building the disk image, it is used to flash an SD card. It is worth noting that this is an *exclusive* copy, that is to say that the card's contents are **completely removed** before being replaced with those of the disk image. In our case, the image occupies about 600MB of memory, which makes it compatible with medium-capacity SD cards. However, it is recommended to use cards with a capacity of **at least 4GB**, to guarantee that the system has enough space to store its temporary files, as well as the program SAM and the files it generates.

### With the dedicated script

The script `flash.sh` copies the disk image on a memory drive, whose device path is given as argument. This path, beginning with `/dev/`, can be found with the command `lsblk` or Ubuntu's disk utility, which should show an entry for the SD card when it is inserted in the computer's reader. In this utility's interface, when the SD card is selected in the sidebar, the corresponding device path appears in gray in the window's title bar:

![Device path of the SD card](/doc/img/SdCardDevPath.png)

From the folder `sam-imager/`, the command line to enter is:

```sh
./flash.sh /dev/mmcblk0
```

When the command is running, the progress information may hang, but this does not necessarily mean that an error occured. Given that the copy should take less than a minute, it is recommended to wait at least this duration before attempting to interrupt the ongoing task.

### Without the script

The same operation can be performed without the dedicated script nor the rest of SAM Imager, as long as the disk image file `sdcard.img` is available. However, the SD card's device path is still required. From the folder containing the disk image, the command line to enter is:

```sh
dd if=sdcard.img of=/dev/mmcblk0 bs=1M conv=fdatasync status=progress
```

It is actually the same command that is called by the script `flash.sh`. Therefore, the same instructions apply.
