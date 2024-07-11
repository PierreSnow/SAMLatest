# Useful related links

## Gitlab repositories

### Programs deployed on robots' embedded systems

  * [SAM](https://gitlab.isir.upmc.fr/team-sam/SAM): All-in-one program controlling our robotic arm prototypes, including the Cybathlon prosthesis
    * The `README` provides an overview of the code's architecture and main features,
    * The `doc/` folder contains pages documenting some of the program's features and related devices, in both French and English
  * [SAM-Lite](https://gitlab.isir.upmc.fr/team-sam/SAM-Lite): Lightweight version of SAM, deployed on demonstrator prototypes to help beginners get started
    * The `README` contains detailed instructions for setting up a development environment
    * The `doc/` folder contains beginner-level tutorials and a detailed breakdown of a code example

### Utilities

  * [SamJS](https://gitlab.isir.upmc.fr/team-sam/samjs): Dynamic Web interface to remotely monitor SAM's operation and visualize EMG signals
  * [SAM Imager](https://gitlab.isir.upmc.fr/team-sam/sam-imager): Command-line utility to generate and flash a disk image of the lightweight operating system hosted on the prototypes and running SAM
    * The image is pre-packaged with all required runtime dependencies as well as useful `udev` rules
  * [MosquittoPP](https://gitlab.isir.upmc.fr/team-sam/mosquittopp): Communication utility using the MQTT protocol
    * Required as a submodule in the SAM program, at the path `/src/ux/mosquittopp/`

## Online resources

### Shared folders in the lab's cloud

  * [SAM_DOC](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC&fileid=10713515): Main shared folder for documentation
    * [Annexes doc technique](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Annexes%20doc%20technique&fileid=20446012): Additional files for technical documentation (mostly visual assets uploaded to ClickUp)
    * [Electronique](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Electronique&fileid=10713516): KiCad projects for our custom-made printed circuit boards
    * [Proto Cyb v3.8](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Proto%20Cyb%20v3.8&fileid=31307163): Technical documentation and resources for the Cybathlon prosthesis's current iteration (07/2024)
      * CAD files (in STEP and SolidWorks file formats)
      * Datasheets of components: DC motors, prosthetic hands, sensors, electronic parts etc.
    * [IMG Buildroot](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Logiciels/IMG%20Buildroot&fileid=28315137): Disk image of the embedded OS

### Websites hosted on the lab's domain

  * Our team's [official website](http://team-sam.fr/)
    * Written in French and English
    * Intended for a general audience outside of the lab

### Websites hosted on third-party services

  * [ClickUp](https://app.clickup.com/36893433/v/l/t/36893433): a collaborative workspace used by our Cybathlon team to keep track of training sessions, prosthesis modifications and upcoming competitions
    * Written in French
    * The category « Tutos et infos générales » contains pages documenting SAM and the Cybathlon prosthesis, in the style of wiki articles
    * Several of these pages are relevant to all prototypes, not only the Cybathlon prosthesis
  * Our team's [official Instagram account](https://www.instagram.com/team_smart_arm)
    * Written in English
  * Our cybathletic club's [page on HelloAsso](https://www.helloasso.com/associations/paris-cybathletique-club)
    * Written in French
