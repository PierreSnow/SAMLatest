# Entrées analogiques et signaux EMG

## Entrées disponibles

L'emboîture du prototype Cybathlon peut accueillir jusqu'à huit électrodes de surface, dont les mesures de tension électrique sont transformées en signaux numériques par quatre convertisseurs analogique-numérique (*ADC*), montés sur la face inférieure du *shield* et communiquant en I2C avec la carte RPi. Chaque convertisseur comporte quatre voies (*channels*), ce qui permet au système embarqué de manipuler jusqu'à seize signaux électriques en entrée. Il n'y a donc, en principe, aucune difficulté à répartir les huit signaux EMG sur ces seize entrées analogiques potentielles. Les convertisseurs étant numérotés de 0 à 3, de même que leurs voies respectives, on utilise la notation abrégée "AnCm" pour indiquer la voie `m` du convertisseur `n`.

Le *shield* expose les seize entrées analogiques par des trous de liaison, situés entre le bloc d'interrupteurs DIP et le connecteur associé à la RoboClaw. Les trous sont groupés en colonnes de trois (signal-masse-5V). De plus, les voies A0C2 et A0C3 sont reliées à deux trous du groupe étiqueté `EMGs`, sur le bord supérieur du *shield*.

![Entrées analogiques sur le *shield*](/doc/img/AnalogInputsShield.png)

Afin d'y brancher les fils acheminant les signaux EMG, ces trous accueillent des connecteurs Molex Mini Spox mâles à trois broches, montés sur la face supérieure du *shield*. Cependant, l'espacement latéral des trous est trop faible pour pouvoir monter un connecteur sur chacune des seize entrées. En pratique, seule une entrée sur deux peut accueillir un connecteur. Sur le prototype Cybathlon, huit connecteurs Molex sont installés sur les colonnes correspondant aux voies paires des quatre convertisseurs.

## Câblage

Entre les éléctrodes et le *shield*, les signaux EMG transitent par un collecteur, petite carte logée au dessus du moteur du coude et reliant les fils des différentes électrodes à ceux d'un même câble multi-conducteurs. Sur son bord supérieur, la face avant du collecteur comporte deux connecteurs Molex mâles, à 4 et 6 broches respectivement. Deux de ces broches sont connectées à la masse et au 5V, tandis que les huit autres sont destinées à acheminer les signaux EMG. Sur la face arrière du collecteur, ces broches sont étiquetées avec des numéros de 1 à 8. *En principe*, chacune des huit électrodes est connectée à la broche de même numéro.

![Branchements sur le collecteur](/doc/img/CollectorWiring.png)

Le câble multi-conducteurs achemine les signaux EMG depuis le collecteur jusqu'au *shield*, où ses fils sont répartis sur les différentes entrées analogiques par 7 connecteurs Molex femelles. Le branchement des électrodes 1 et 2 se fait par un même connecteur Molex à quatre broches, sur le groupe étiqueté `EMGs`. Celui de chaque autre électrode se fait par un connecteur à trois broches sur une des colonnes du bloc étiqueté `AN IN`.

## Affectation des entrées

Jusqu'en août 2023, seulement six signaux EMG étaient en fonction, affectés aux entrées analogiques de la manière suivante :

  1. A0C2
  1. A0C3
  1. A2C2
  1. A2C0
  1. A3C2
  1. A3C0

De plus, la voie A1C0 était mobilisée pour détecter l'état du groupe de trois boutons poussoirs situé sur le poignet. Le connecteur associé à la voie A1C2 était également occupé, mais seule la broche de masse était branchée à un fil, ce qui laissait la possibilité d'accéder à l'entrée analogique elle-même.

Étant donnée cette affectation, trois voies étaient encore disponibles et pouvaient assez facilement être aménagées pour recevoir des voies EMG supplémentaires. D'une part, la voie A1C2, déjà munie d'un connecteur mais dont la broche de signal était encore libre. D'autre part, les voies A0C0 et A0C1 accessibles sur la face supérieure du *shield*. Or, les trous de liaison exposant ces deux voies sont côte-à-côte, ce qui impose d'en choisir une seule à munir d'un connecteur. Pour conserver la cohérence avec les entrées déjà affectées, c'est A0C0 qui a été privilégiée.

## Optimiser la lecture des entrées analogiques

Lorsque plusieurs voies d'un même convertisseur sont occupées, les signaux correspondant doivent être lus un par un. Or, le temps de traitement d'un signal par un convertisseur est incompressible. Pour minimiser la durée requise pour lire la totalité des signaux, on cherche donc à paralléliser au maximum les étapes de traitement des signaux entre les quatre ADC. Dans la configuration y six signaux, chaque convertisseur est chargé du traitement de deux signaux, ce qui permet de lire toutes les valeurs en seulement deux « salves ». Cette approche est optimale (ou presque) car lire six signaux en une seule salve requerrait six convertisseurs et non quatre.

Cependant, si l'on choisit les voies A0C0 et A1C2 pour l'ajout des deux signaux EMG sans changer l'affectation des voies déjà occupées, la lecture des signaux des huit électrodes devient sub-optimale. En effet, l'ADC1 ne traite qu'un signal (sur sa voie 2) tandis que l'ADC0 se retrouve chargé du traitement de trois signaux (sur ses voies 0, 2 et 3), ce qui exigerait donc que les signaux soient lus en trois salves plutôt que deux. Une solution simple consiste à changer l'affectation des voies pour équilibrer le traitement entre les quatre convertisseurs : la voie A0C0 est affectée à la lecture de l'état des boutons du poignet, tandis que les signaux EMG sont répartis ainsi sur les entrées analogiques.

  1. A0C2 Blanc
  1. A0C3 Bleu
  1. A2C2 Orange
  1. A2C0 Vert
  1. A3C2 Noir-blanc
  1. A3C0 Noir-rouge
  1. A1C2 Noir-orange
  1. A1C0 Noir-vert
