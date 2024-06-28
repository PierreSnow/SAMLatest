# Câblage du prototype de perceuse

## Moteurs

Les moteurs utilisés dans ce prototype sont deux moteurs à courant continu alimentés en 12V (modèle JGY-370), avec transmission à renvoi d'angle et encodeur. Ils sont placés de façon à ce que leurs axes de rotation soient perpendiculaires, pour actionner les mouvements de lacet ("pan") et de tangage ("tilt") du bloc perceuse. Pour chaque moteur, une même nappe de 6 fils assure le branchement au moteur et à l'encodeur. Les fonctions de ces fils sont les suivantes :

* Blanc - Alimentation moteur
* Bleu - Alimentation encodeur (+)
* Vert - Signal encodeur (+)
* Jaune - Signal encodeur (-)
* Noir - Alimentation encodeur (-)
* Rouge - Alimentation moteur

Contrairement à celle des autres fonctions, la polarité de l'alimentation d'un moteur (fils blanc et rouge) est intervertible. Cependant, il est préférable de choisir cette polarité de façon à ce que le sens de rotation du moteur corresponde au sens de mesure de l'encodeur. Ici, le câble rouge du moteur "pan" est donc relié à la borne M1A tandis que celui du moteur "tilt" est relié à M2B.

## RoboClaw

Pour ses branchements extérieurs, la carte RoboClaw (modèle V5C) comporte deux groupes de connexions :

* En bas, 25 broches nues, dont 11 sont occupées sur ce prototype
  * 3 pour la communication avec la carte RPi
  * 6 pour la réception des signaux des encodeurs
  * 2 pour les interrupteurs de fin de course
* En haut, un bornier à vis à 6 trous
  * 4 pour l'alimentation des deux moteurs
  * 2 pour l'alimentation de la RoboClaw

*Voir plus bas schéma de branchement*

## Câbles multi-conducteurs

Au total, il faut donc 6 + 4 + 2 = 12 fils pour les branchements entre la RoboClaw et les moteurs. Ces 12 fils sont répartis entre deux câbles multi-conducteurs :

* Câble à 8 fils
  * D'un côté, des embouts SL 2×1 pour se brancher sur les broches nues de la RoboClaw
  * De l'autre, deux connecteurs Molex Mini Spox femelles, à 6 et 2 broches
* Câble à 4 fils
  * D'un côté, des fils dénudés pour être insérés dans le bornier
  * De l'autre, un connecteur Molex femelle à 4 broches

## Collecteur

Le collecteur est une petite carte à trous qui facilite les connexions entre moteurs et RoboClaw. Il n'embarque aucun composant passif ou actif, et remplit uniquement une fonction de routage, qui s'appuie sur les pistes parallèles de la carte ainsi que 9 courts fils soudés d'un trou à un autre. Pour ses branchements extérieurs, il se divise en trois groupes de connexions :

* À gauche, vers les moteurs et encodeurs
  * 2 connecteurs Molex mâles horizontaux à 6 broches
  * Celui du bas branché à la nappe du moteur "pan"
  * Celui du haut branché à la nappe du moteur "tilt"
* À droite, vers la RoboClaw
  * 2 connecteurs Molex mâles horizontaux
  * Celui à 6 broches branché au câble à 8 fils
  * Celui à 4 broches branché au câble à 4 fils
* Au milieu, vers les interrupteurs de fin de course
  * 3 connecteurs Molex mâles à 2 broches
  * Celui du haut branché au câble à 8 fils
  * Celui de droite branché à l'interrupteur du moteur "pan"
  * Celui de gauche branché à l'interrupteur du moteur "tilt"

## Schémas de branchement

Ces schémas reprennent les couleurs de fils tels qu'ils apparaissent dans les branchements actuels (05/24). Les cases gris clair correspondent aux fils blancs, tandis que les cases gris sombre correspondent aux fils noirs. Les cases présentant deux moitiés triangulaires de couleurs différentes correspondent aux fils bicolores noir-rouge et noir-blanc.

### RoboClaw

![Câblage sur la RoboClaw](/doc/img/DrillRcWiring.png)

### Collecteur

![Câblage du collecteur](/doc/img/DrillCollectorWiring.png)
