# SAM

## Architecture

The source code of SAM is organized following this architecture:

  * `builddir` - Where Meson outputs temporary and executable files during compilation. Do not modify.
  * `doc` - Files related to documentation.
  * `meson` - Meson configuration files (see Meson documentation). Should only be modified when setting up the development environment.
  * `src` - The source code itself: everything that is compilable
    * `components` - Software interfaces for all of the robot's components
      * `external` - Components that are not fixed to the robot
      * `internal` - Parts of the robot located inside the carter
    * `control` - Control sub-programs. All files at the root of this folder define classes that inherit from `ThreadedLoop`.
      * `algo` - Generic control laws.
    * `sam` - The core of the SAM program
      * Namespace `SAM` - Loads all of the robot's components, by category
      * Class `SAManager` - Handles the startup procedure and main menu
    * `ui` - Components with which the user interacts
    * `utils` - Toolboxes, mainly for communication protocols and linear algebra
    * `ux` - Backbone of SAM's interactive features

The files at the project's root include

  * `meson.build` - Compilation instructions for Meson to build the project
  * `README.md` - The file that you are currently reading
  * `S99sam` - Executable Bash script for autostarting SAM on robot startup, should be copied to remote `/etc/init.d/` folder

## Setting up the development environment

### SDK

Download the latest SDK from the [lab's cloud](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Softwares/IMG%20Buildroot&fileid=28315137) and install it in `/opt/sam-sdk`:

```sh
sudo mkdir -p /opt/sam-sdk
sudo chown $USER:$USER /opt/sam-sdk
tar -xf arm-buildroot-linux-gnueabihf_sdk-buildroot.tar.gz --directory /opt/sam-sdk
```

### Ubuntu essentials

Install `ninja-build` package

```sh
sudo apt install ninja-build
```

Install Meson with `pip` (do not use the `apt` package, which is too old):

```sh
sudo apt install python3-pip
pip3 install --user meson
```

### Visual Studio Code

#### Setting up Visual Studio Code

Download and install Visual Studio Code : https://code.visualstudio.com/

Open Visual Studio Code.

Install the Meson extension.

Open the SAM folder in Visual Studio Code.

#### Using Visual Code

Some specific commands were defined for our project in Visual Studio Code. They are available in the Menu `Terminal > Run Task…`. Then select :
- *Setup Meson* - Called automatically by the *Build* command each time `meson.build` is modified.
- *Build*
- *Deploy* - Copy the executable file from local (computer's drive) to remote (RPi's filesystem)

### GitKraken (optional)

If you prefer to use a Git client with a GUI rather than typing commands, you can use GitKraken, which is available for Linux. Obviously other alternatives exist, such as dedicated VSCode extensions, SmartGit or GitFiend.

Download the stand-alone version from this [link](https://www.gitkraken.com/download-stand-alone?utm_source=sales&utm_medium=email&utm_campaign=Sorbonne) and install it.

Download the license for Sorbonne Université from the [lab's Zulip topic](https://zulip.isir.upmc.fr/#narrow/stream/4-general/topic/Gitkraken).

When opened for the first time, GitKraken ask for the .dat license file, select the license file.

Clone the SAM repo : `Clone > Clone from URL` with this URL : `https://gitlab.isir.upmc.fr/team-sam/SAM.git`

![Screenshot from GitKraken for cloning with URL](/doc/GitKraken_clone.png)

If GitKraken asks to "connect to the service", enter your ISIR login and password.

Select **Yes** to initialize submodules.

> We need the stand-alone version as the SAM repo is a private GitLab repo and cannot be handled by the free GitKraken client. To this day, the given license file is for 2022-2023 only. If we don't have a license file for the next years or if we stop using GitKraken, maybe we'll have to use a public repo (or find another solution). Git commands might be enough if you don't want to use GitKraken, but be careful that the /src/ux/mosquittopp folder is a submodule.
