# Branchements sur un rotateur de poignet

## Généralités

Sur un rotateur de prothèse de poignet compatible avec le standard *Quick Disconnect Wrist*, chaque extrémité (distale et proximale) est dotée d'éléments de contact électrique pour la transmission de signaux et de puissance vers la main :

  * L'extrémité distale expose un connecteur coaxial comportant 4 anneaux et destiné à être branché à une main prothétique
  * L'extrémité proximale expose des broches groupées par 2 ou 3, disposées sur le périmètre du rotateur et sur lesquels sont fixés des connecteurs femelles dits « haricot »

Ces derniers tiennent ce nom de leur forme légèrement incurvée, qui permet de suivre la courbure du cercle où sont disposées les broches, mais aussi de détromper leur sens de branchement.

## Connecteur coaxial

Les anneaux métalliques du connecteur, du plus proximal (près de l'embase) au plus distal (loin de l'embase), correspondent aux signaux suivants

  * GND - Masse
  * VCC - Alimentation à 7.4V
  * EMG1 - Signal analogique commandant l'ouverture de la main
  * EMG2 - Signal analogique commandant la fermeture de la main

![Affectation des anneaux du connecteur coaxial](/doc/img/CoaxialPlugRings.png)

## Connecteurs « haricot »

### Groupes

Les broches sur le périmètre du rotateur sont groupées par 2 ou 3. Un groupe de 2 correspond soit à une paire GND-VCC, soit à des broches pour commander le moteur du rotateur (non applicable ici). Un groupe de 3 contient toujours une broche de signal ainsi qu'une paire GND-VCC côte-à-côte, avec la broche GND au milieu. En pratique, on utilise exclusivement les groupes de 3 car ils suffisent pour transmettre les signaux sur les 4 anneaux du connecteur coaxial.

![Vue rapprochée de face des broches sur l'extrémité proximale du rotateur](/doc/img/BeanConnectorsRotator.png)

Naturellement, le connecteur haricot côté fil présente des connexions en miroir de celles des groupes de 3 broches sur le rotateur.

![Affectation des broches sur le connecteur haricot](/doc/img/BeanConnectorsWire.png)

### Disposition sur le périmètre

Sur les rotateurs OttoBock, les groupes de broches sont disposés de façon symétrique, ce qui n'aide pas à distinguer le « haut » du « bas ». Pour lever cette ambiguïté, des numéros devraient être lisibles à côté de chaque groupe suivant le schéma ci-contre :

![Vue de face de l'extrémité proximale d'un rotateur OttoBock](/doc/img/BeanConnectorsPerimeterA.png)

Sur les rotateurs RSL Steeper, l'extrémité proximale ne comporte que 4 groupes, également disposés de façon symétrique. Si aucune numérotation ne permet de se repérer, il faut se résoudre à identifier au multimètre les groupes correspondant aux différentes voies EMG.

![Vue de face de l'extrémité proximale d'un rotateur RSL](/doc/img/BeanConnectorsPerimeterB.png)
