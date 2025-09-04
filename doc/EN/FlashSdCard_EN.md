# Using a disk image of the embedded system

*N.B. It is highly recommended to read the entirety of this document before following the steps described below*

## Principle

In order to make them easier to deploy and reproduce, all our prototypes are based on the same base software architecture. This architecture comprises the program SAM itself, as well as the operating system embedded on the RPi board. This system is Debian-based and designed specifically for the RPi boards. Even though it is similar to a desktop OS, this system is not installed by the RPi board itself, but built on a remote computer, in order to pre-configure some of its features. Then, an SD card is flashed with the system files, on which the RPi board can boot when it is switched on.

## Employ the usual embedded system

The usual embedded system is designed to be suitable for most use cases and development needs with SAM. A disk image of this system can be downloaded [here](https://cloud.isir.upmc.fr/s/2APdpMND538NqLx). After the download is completed, this image must be copied on an SD card. It is worth nothing that this is a "flash" copy, meaning that the card's contents must be **completely erased** before being replaced with those of the disk image. In our case, the disk image takes about 600MB of disk space, which makes it compatible with medium-capacity SD cards. However, it is recommended to use cards with a capacity of **at least 4GB**, to guarantee that the system has enough space to store its temporary files, as well as the program SAM and the files it generates.

Flashing the image on the card requires to know its device path. This path, which begins with `/dev/`, can be found with the command `lsblk` or Ubuntu's disk utility, which should show an entry for the SD card when it is inserted in the computer's reader. In this utility's interface, when the SD card is selected in the sidebar, the corresponding device path appears in gray in the window's title bar:

![Device path of the SD card](/doc/img/SdCardDevPath.png)

Before flashing, make sure that all the previous partitions on the SD card have been formatted. Then, from the folder containing the disk image, the command line to enter is:

```sh
dd if=sdcard.img of=/dev/mmcblk0 bs=1M conv=fdatasync status=progress
```

When the command is running, the progress information may hang, but this does not necessarily mean that an error occured. Given that the copy should take less than a minute, it is recommended to wait at least this duration before attempting to interrupt the ongoing task.

## Generate a disk image

This step is relevant only if you plan to **modify the embedded system's configuration** in order to add or modify features. Given the time required to generate a disk image from a new configuration (several hours of building), first make sure that the usual embedded system is indeed not suitable for your use case.

In the software architecture, the embedded system is pre-configured and built with Buildroot, a utility for creating embedded Linux systems. In order to make this utility easier to employ, a configuration environment was created and versioned in the repository [SAM Imager](https://gitlab.isir.upmc.fr/team-sam/sam-imager/)). In addition to a folder structure following that of a Buildroot project, this environment includes:

  * configuration files corresponding to the embedded system's usual settings
  * patches applied to the Linux kernel
  * Shell scripts to access the environment's main features (`build.sh` and `pull.sh`)

Once built, the disk image is located at the path `sam-imager/buildroot-build/images/sdcard.img`. Then, calling the script `flash.sh` copies the disk image on a memory drive, whose device path is given as argument. From the folder `sam-imager/`, the command line to enter is:

```sh
./flash.sh /dev/mmcblk0
```
