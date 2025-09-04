# Utiliser une image disque du système embarqué

*N.B. Il est fortement conseillé de lire entièrement ce document avant d'appliquer les étapes qui y sont décrites*

## Principe

Afin de faciliter leur déploiement et leur reproduction, nos prototypes sont tous construits sur la même architecture logicielle de base. Cette architecture comprend le programme SAM lui-même, ainsi que le système d'exploitation embarqué sur la carte RPi. Celui-ci est un système dérivé de Debian et conçu spécifiquement pour les cartes RPi. Bien qu'il soit proche d'un OS de bureau, ce système n'est pas installé par la carte RPi elle-même, mais généré sur un ordinateur distant afin de pré-configurer certaines de ses fonctionnalités. Puis, les fichiers du système ainsi généré sont copiés sur une carte SD, que la carte RPi lit lorsqu'elle démarre.

## Employer le système embarqué habituel

Le système embarqué habituel est conçu pour convenir à la plupart des cas d'usage et de développement de SAM. Une image disque de celui-ci est téléchargeable [ici](https://cloud.isir.upmc.fr/s/2APdpMND538NqLx). À l'issue du téléchargement, elle doit être copiée sur une carte SD. Il est à noter qu'il s'agit d'une « copie exclusive » (copie "flash"), c'est-à-dire que le contenu de la carte SD doit être **intégralement supprimé** avant d'être remplacé par celui de l'image disque. Dans notre cas, l'image disque occupe un espace d'environ 600Mo, ce qui la rend compatible avec des modèles de carte SD de capacité moyenne. Il est toutefois recommandé d'employer une carte SD d'**au moins 4Go**, pour garantir que le système dispose d'assez d'espace pour stocker ses fichiers temporaires, ainsi que le programme SAM et les fichiers que celui-ci produit.

La copie de l'image sur la carte requiert de connaître le chemin « matériel » de celle-ci. Ce chemin, qui commence par `/dev/`, peut être identifié grâce à la commande `lsblk` ou l'utilitaire de disques d'Ubuntu, qui devrait faire apparaître la carte SD une fois qu'elle est insérée dans le lecteur de l'ordinateur. Dans l'interface de cet utilitaire, lorsque la carte est sélectionnée dans la barre latérale, le chemin correspondant apparaît en gris dans la barre de titre de la fenêtre :

![Chemin « matériel » de la carte SD](/doc/img/SdCardDevPath.png)

Avant de copier l'image disque, assurez-vous que toutes les partitions précédentes de la carte SD ont été formatées. Puis, depuis le dossier contenant l'image disque, la ligne de commande à entrer est alors :

```sh
dd if=sdcard.img of=/dev/mmcblk0 bs=1M conv=fdatasync status=progress
```

Pendant l'exécution de la commande, l'affichage de la progression peut se figer, mais cela ne signifie pas forcément qu'une erreur s'est produite. Étant donné que la copie devrait prendre moins d'une minute, il est conseillé de patienter au moins cette durée avant de tenter d'interrompre la tâche en cours.

## Générer une image disque

Cette étape n'est pertinente que si vous comptez **modifier la configuration du système embarqué** afin d'ajouter ou modifier des fonctionnalités. Étant donné le temps requis pour générer une image disque à partir d'une nouvelle configuration (plusieurs heures de compilation), assurez-vous d'abord que le système embarqué habituel est effectivement inapproprié pour votre cas d'usage.

Dans l'architecture logicielle, le système embarqué est pré-configuré et généré à l'aide de Buildroot, un utilitaire de création de systèmes Linux embarqués. Pour faciliter l'emploi de cet utilitaire dans notre cas de figure, un environnement de configuration a été créé et versionné dans le dépôt [SAM Imager](https://gitlab.isir.upmc.fr/team-sam/sam-imager/). Outre une structure de dossiers reprenant celle d'un projet Buildroot, cet environnement inclut :

  * des fichiers de configuration correspondant aux réglages habituels du système embarqué
  * des modifications (*patches*) appliquées au noyau Linux
  * des scripts Shell donnant accès aux principales fonctionnalités de l'environnement de configuration (`build.sh` et `pull.sh`)

Une fois générée, l'image disque est située au chemin `sam-imager/buildroot-build/images/sdcard.img`. Le script `flash.sh` peut alors être appelé pour effectuer une copie de cette image disque sur un support mémoire, dont le chemin « matériel » est passé en argument. Depuis le dossier `sam-imager/`, la ligne de commande à entrer est alors :

```sh
./flash.sh /dev/mmcblk0
```
