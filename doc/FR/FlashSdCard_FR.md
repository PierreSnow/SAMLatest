# Utiliser une image disque du système embarqué

## Principe

Afin de faciliter leur déploiement et leur reproduction, nos prototypes sont tous construits sur la même architecture logicielle de base. Cette architecture comprend le programme SAM lui-même, ainsi que le système d'exploitation embarqué sur la carte RPi. Celui-ci est un système dérivé de Debian et conçu spécifiquement pour les cartes RPi (Raspberry Pi OS, anciennement Raspbian). Bien qu'il soit proche d'un OS de bureau, ce système n'est pas installé par la carte RPi elle-même, mais généré sur un ordinateur distant afin de pré-configurer certaines de ses fonctionnalités. Puis, les fichiers du système ainsi généré sont copiés sur une carte SD, que la carte RPi lit lorsqu'elle démarre.

## Générer une image disque

Le système embarqué est pré-configuré et généré à l'aide de Buildroot, un utilitaire de création de systèmes Linux embarqués. Pour faciliter l'emploi de cet utilitaire dans notre cas de figure, un environnement de configuration a été créé et versionné dans le dépôt [SAM Imager](https://gitlab.isir.upmc.fr/team-sam/sam-imager/-/tree/master?ref_type=heads)). Outre une structure de dossiers reprenant celle d'un projet Buildroot, cet environnement inclut :

  * des fichiers de configuration correspondant aux réglages habituels du système embarqué
  * des modifications (*patches*) appliquées au noyau Linux
  * des scripts Shell donnant accès aux principales fonctionnalités de l'environnement de configuration (`build.sh` et `pull.sh`)

Une fois générée, l'image disque est située au chemin `sam-imager/buildroot-build/images/sdcard.img`.

## Copier une image sur une carte SD

À l'issue de la génération de l'image disque, celle-ci doit être copiée sur une carte SD. Il est à noter qu'il s'agit d'une « copie exclusive » (copie "flash"), c'est-à-dire que le contenu de la carte SD est **intégralement supprimé** avant d'être remplacé par celui de l'image disque. Dans notre cas, l'image disque occupe un espace d'environ 600Mo, ce qui la rend compatible avec des modèles de carte SD de capacité moyenne. Il est toutefois recommandé d'employer une carte SD d'**au moins 4Go**, pour garantir que le système dispose d'assez d'espace pour stocker ses fichiers temporaires, ainsi que le programme SAM et les fichiers que celui-ci produit.

### Avec le script dédié

Le script `flash.sh` effectue une copie de l'image disque sur un support mémoire, dont le chemin « matériel » est passé en argument. Ce chemin, qui commence par `/dev/`, peut être identifié grâce à la commande `lsblk` ou l'utilitaire de disques d'Ubuntu, qui devrait faire apparaître la carte SD une fois qu'elle est insérée dans le lecteur de l'ordinateur. Dans l'interface de cet utilitaire, lorsque la carte est sélectionnée dans la barre latérale, le chemin correspondant apparaît en gris dans la barre de titre de la fenêtre :

![Chemin « matériel » de la carte SD](/doc/img/SdCardDevPath.png)

Depuis le dossier `sam-imager/`, la ligne de commande à entrer est alors :

```sh
./flash.sh /dev/mmcblk0
```

Pendant l'exécution de la commande, l'affichage de la progression peut se figer, mais cela ne signifie pas forcément qu'une erreur s'est produite. Étant donné que la copie devrait prendre moins d'une minute, il est conseillé de patienter au moins cette durée avant de tenter d'interrompre la tâche en cours.

### Sans le script

La même opération est réalisable sans le script dédié ni le reste de SAM Imager, du moment qu'on dispose du fichier `sdcard.img` que l'on souhaite copier. D'autre part, il reste nécessaire d'identifier le chemin « matériel » de la carte SD. Depuis le dossier contenant l'image disque, la ligne de commande à entrer est alors :

```sh
dd if=sdcard.img of=/dev/mmcblk0 bs=1M conv=fdatasync status=progress
```

C'est en réalité la même commande que celle appelée par le script `flash.sh`. Les mêmes consignes s'appliquent donc.
