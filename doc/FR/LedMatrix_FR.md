# Affichage par matrice de DEL

## Principe

Pour une personne peu familière avec le fonctionnement de la prothèse Cybathlon, il est impossible de déduire par observation quelles activités myoélectriques sont produites par son porteur, ni quels sont les mouvements artificiels qui en résultent. Dans le contexte de la compétition, l'objectif est de rendre ces activités plus accessibles au public, au travers d'éléments visuels dynamiques. À cette fin, une matrice de DEL est installée sur l'avant-bras de la prothèse, pour matérialiser les mesures EMG instantanées par des jauges verticales.

## Fabrication

Cette matrice de DEL est fabriquée à partir de bandes de LED adressables (modèle APA102) disposées en zig-zag et collées à la surface d'un morceau rectangulaire de chambre à air pour faciliter la manipulation. Les extrémités des bandes consécutives sont connectées par des fils soudés à la main afin de former une seule chaîne de DEL. Du fait des contraintes spatiales sur la coque supérieure de l'avant-bras, le nombre de lignes a été fixé à 4, chaque ligne correspondant à une bande de DEL. Le nombre de colonnes, quant à lui, est égal au nombre de voies EMG, soit 8.

Du fait de la disposition en zig-zag et des dimensions de la matrice (4 lignes soit 3 demi-tours), les deux extrémités de la chaîne de DEL sont situées du même côté de la matrice. Pour faciliter le passage des fils vers l'intérieur de l'avant-bras, la matrice est fixée sur l'avant-bras avec ces extrémités du côté du coude.

## Branchement

Les diodes étant des composants polarisés, la chaîne de DEL a une orientation. Celle-ci est indiquée par les flèches imprimées à côté de chaque DEL, qui symbolisent le sens de « propagation » du signal. L'extrémité vers la base des flèches correspond à l'« entrée » du signal et doit être connectée au port SPI de la carte RPi. De même que pour le bracelet de DEL, ce branchement se fait avec une nappe de 4 fils colorés se terminant par un connecteur Molex Mini Spox femelle à 5 broches. L'extrémité opposée, vers la pointe des flèches, correspond à la « sortie » du signal, et n'a besoin d'être branchée que si l'on souhaite prolonger la chaîne de DEL avec celles du bracelet à la chaîne. À cette fin, cette extrémité est soudée à une autre nappe de 4 fils se terminant par un connecteur Molex mâle à 5 broches. De cette façon, la « sortie » de la matrice peut être branchée à l'« entrée » du bracelet pour former une seule et même chaîne de 42 DEL.

Le code couleur des fils est le suivant :

| Fonction            | Couleur | Couleur alternative |
|:-------------------:|:-------:|:-------------------:|
| Masse (*GND*)       | Vert    | Noir                |
| Données (*DI/DO*)   | Jaune   | Blanc               |
| Horloge (*CI/CO*)   | Orange  | Gris                |
| Alimentation (*5V*) | Rouge   | Rose                |

Du côté de la carte RPi, la répartition de ces 4 fils sur les broches du connecteur Molex requiert de **croiser deux fils**, tel qu'illustré sur l'image ci-dessous :

![Branchement d'une bande de DEL à un connecteur Molex à 5 broches](/doc/img/LedStripWiring.png)

## Adressage

Chacune des 32 DEL constituant la matrice est associée à une adresse, qui correspond à sa position le long de la chaîne (en commençant à 0). Quand la matrice est placée sur l'avant-bras avec les nappes de fil du côté du coude, la première DEL de la chaîne est située en bas à gauche (face latérale extérieure de l'avant-bras), tandis que la dernière DEL (bracelet non inclus) est située en haut à gauche (face supérieure de l'avant-bras). Le tableau suivant indique l'adresse de chaque DEL de la matrice dans cette configuration :

```
Sortie <- 31 30 29 28 27 26 25 24 <
        > 16 17 18 19 20 21 22 23 ^
        ^ 15 14 13 12 11 10 9  8  <
Entrée -> 0  1  2  3  4  5  6  7  ^
```

## Affichage

Chacune des 8 colonnes de la matrice est associée à une des 8 électrodes, et affiche sous la forme d'une jauge l'activité musculaire tel que mesurée par l'électrode. Cette jauge comporte 5 niveaux (de 0 à 4) qui suivent une échelle relative proportionnelle au seuil défini pour cette électrode. Chaque niveau de 0 à 3 correspond à un quart de l'intervalle allant de 0 au seuil, tandis que le niveau 4 correspond aux valeurs supérieures au seuil :

```
gaugeLevel = min(4, (4 * emgValue) / emgThreshold);
```

Sur une colonne donnée, les DEL s'allument de bas en haut et de la même couleur, pour faciliter l'identification de l'électrode correspondante. À cette fin, le tableau des adresses est utilisé pour identifier quelles DEL allumer, et de quelle couleur, selon les niveaux des 8 jauges.
