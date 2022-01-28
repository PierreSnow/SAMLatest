# SAM

## SDK

Download the latest SDK.

Install it in a /opt/sam-sdk folder :
```
sudo mkdir -p /opt/sam-sdk
sudo chown $USER:$USER /opt/sam-sdk
tar -xf arm-buildroot-linux-gnueabihf_sdk-buildroot.tar.gz --directory /opt/sam-sdk
```

## Ubuntu essentials

Install ninja-build package : `sudo apt install ninja-build`

Install meson with pip (do not use the apt package that is too old):
```
sudo apt install python3-pip
pip3 install --user meson
```

## GitKraken

Download GitKraken stand-alone version from this [link](https://www.gitkraken.com/download-stand-alone?utm_source=sales&utm_medium=email&utm_campaign=Sorbonne) and install it. 

Download the license for GitKraken from Sorbonne Université. 

At frist opening, GitKraken ask for the .dat license file, select the file previously downloaded. 

Clone the SAM repo : `Clone > Clone from URL` with this URL : `https://gitlab.isir.upmc.fr/team-sam/SAM.git`

![Screenshot from GitKraken for cloning with URL](/doc/GitKraken_clone.png)

If GitKraken ask you to "connect to the service", enter your ISIR id and password.

Select **Yes** to initialise submodules.

> We need the stand-alone version as the SAM repo is a private GitLab repo and cannot be handle by the free GitKraken client. To date, the given license file is for 2021-2022 only. If we don't have a license file for the next years or if we stop using GitKraken, maybe we'll have to use a public repo (or find another solution). Git command-lines might be enough if you don't want to use GitKraken, but be careful that the /src/ux/mosquittopp folder is a submodule.


## Visual Studio Code

### Setting up Visual Studio Code

Download and install Visual Studio Code : https://code.visualstudio.com/

Open Visual Studio Code.

Install the Meson extension.

Open the SAM folder in Visual Studio Code.

### Using Visual Code

Some specific commands were defined for our project in Visual Studio Code. To use them, press `Ctrl + Shift + B`. Then select :
- Setup Meson (Use it the first time and every time the meson.build file is modified. It is also executed automatically by the Build command when needed.)
- Build 
- Deploy 