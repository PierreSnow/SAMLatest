# Useful related links

## Gitlab repositories

### Programs deployed on robots' embedded systems

  * [SAM](https://gitlab.isir.upmc.fr/team-sam/SAM): all-in-one program controlling our robotic arm prototypes, including the Cybathlon prosthesis
  * [SAM-Lite](https://gitlab.isir.upmc.fr/team-sam/SAM-Lite): lightweight version of SAM, deployed on demonstrator prototypes to help beginners get started
    * Contains detailed instructions to set up a development environment

For both repositories:
  * The [Readme](https://gitlab.isir.upmc.fr/team-sam/SAM/-/blob/dev-sebastien/README.md) provides an overview of the code's architecture and main features,
  * The `/doc/` folder contains pages documenting the program's features and related devices

### Utilities

  * [SAM Imager](https://gitlab.isir.upmc.fr/team-sam/sam-imager): command-line utility to generate the disk image of the lightweight operating system hosted on the prototypes and running SAM
    * The image is pre-packaged with all required runtime dependencies as well as useful `udev` rules
  * [MosquittoPP](https://gitlab.isir.upmc.fr/team-sam/mosquittopp): communication utility using the MQTT protocol
    * Required as a submodule in the SAM program, at the path `/src/ux/mosquittopp/`

## Online

## Third-party

* [ClickUp](https://app.clickup.com/36893433/v/l/t/36893433): a collaborative workspace used by our Cybathlon team to keep track of training sessions, prosthesis modifications and upcoming competitions
  * Written in French
  * The category « Tutos et infos générales » contains pages documenting SAM and the Cybathlon prosthesis, in the style of wiki articles
  * Several of the pages are relevant to all prototypes, not only the Cybathlon prosthesis
* Our team's [official website](http://team-sam.fr/)
  * Written in French and English
  * Intended for a general audience outside of the lab
* Our team's [official Instagram account](https://www.instagram.com/team_smart_arm)
  * Text written in English

## Shared folders in the lab's cloud

  * [SAM_DOC](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC&fileid=10713515): Main shared folder for documentation
    * [Annexes ClickUp](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Annexes%20ClickUp&fileid=20446012): Modifiable files (mostly visual assets uploaded to ClickUp) for technical documentation
    * [Electronique](https://cloud.isir.upmc.fr/apps/files/?dir=/SAM_DOC/Electronique&fileid=10713516): KiCad projects for our custom-made printed circuit boards
