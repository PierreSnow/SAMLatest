# Poignet à deux degrés de liberté couplés

## Contexte

Une des pistes pour l'extension des capacités motrices de la prothèse Cybathlon consiste à doter celle-ci d'un degré de liberté supplémentaire : la flexion-extension de poignet. En 2021, un premier dispositif de poignet intégrant prono-supination et flexion-extension a été développé et temporairement installé sur la prothèse à des fins de test. Ce dispositif a l'avantage de mettre en mouvement chaque degré de liberté de façon indépendante. Cependant, sa conception mécanique limite notablement les plages d'angles articulaires possibles. En particulier, le poignet ne peut pas dépasser 90° en pronation ou supination, ce qui complique le retournement des gobelets.

Pour s'affranchir de cette limite, un nouveau dispositif de poignet à deux degrés de liberté a été développé en 2023-24 par Pablo Nocito. Celui-ci a la particularité d'introduire un couplage mécanique entre les articulations. En effet, un des moteurs entraîne simultanément la prono-supination et la flexion-extension, tandis que l'autre n'entraîne que la flexion-extension. Par convention, ici on appellera ces actionneurs « moteur rotateur » et « moteur fléchisseur » respectivement.

## Mécanique

### Conventions

On considère la posture de référence suivante, correspondant à des angles articulaires nuls :

  * La main est verticale, pouce vers le haut (ni en pronation ni en supination)
  * La paume est tournée vers l'intérieur et dans le prolongement de l'avant-bras (ni en flexion ni en extension)

Vis-à-vis des éléments mécaniques du poignet, cette posture correspond à l'état suivant :

  * Axe de flexion-extension à la verticale, engrenage spiro-conique en bas
  * Bague de monture de la main coaxiale à la chappe cylindrique du poignet

Dans cette posture, le repère de référence est défini par la convention suivante :

  * Axe X horizontal et dans le prolongement de l'avant-bras, pointant vers l'avant
  * Axe Y horizontal et pointant vers la gauche
  * Axe Z vertical et pointant vers le haut

Il en résulte les sens de rotation suivants :

  * Vitesse angulaire positive en supination, négative en pronation
  * Vitesse angulaire positive en flexion, négative en extension

### Actionnement et transmission

Ce dispositif de poignet bi-articulé est actionné par deux moteurs à courant continu Maxon alimentés en 12V (modèles DCX16L EB SL pour le moteur rotateur et DCX16S EB SL pour le moteur fléchisseur). Chaque moteur est associé à un bloc réducteur GPX16HP et muni d'un encodeur incrémental ENX16 EASY d'une résolution de 1024 pas par tour. En termes de séquence de rotations, le mécanisme produit d'abord la prono-supination (autour de X) puis la flexion-extension (autour de Z).

L'arbre de sortie du réducteur du moteur rotateur est muni d'une roue dentée entraînant une couronne dentée coaxiale à X. C'est cette roue dentée qui guide la prono-supination en rotation continue (*i.e.* sans limite articulaire), et fait également pivoter l'axe de rotation de la flexion-extension.

L'arbre de sortie du réducteur du moteur fléchisseur est muni d'une roue dentée entraînant un arbre intermédiaire coaxial à X et traversant l'intérieur de la couronne dentée. À son extrémité distale, cet arbre entraîne un système de deux engrenages spiro-coniques assurant le renvoi d'angle pour réaliser la rotation autour de Z (flexion-extension).

Lorsque le moteur rotateur tourne mais que le fléchisseur reste immobile, la couronne est mise en mouvement par rapport à l'axe intermédiaire, sur lequel est monté le premier engrenage spiro-conique. Or, l'axe de flexion-extension, sur lequel est monté le second engrenage, est lié à la couronne. Par conséquent, le mouvement de cette dernière produit une rotation du second engrenage autour du premier, c'est-à-dire un mouvement de flexion-extension. Vis-à-vis des sens de rotation, la supination est couplée à la flexion, tandis que la pronation est couplée à l'extension.

### Réduction

*N.B. : Les rapports numériques indiqués ici sont exprimés en valeur absolue et en réduction (tours en entrée notés à droite, tours en sortie notés à gauche)*

Le rapport du bloc réducteur du moteur rotateur est de 21:1, tandis que celui entre la roue dentée et la couronne est de 8:1. Ainsi, il faut 168 tours de l'arbre du moteur rotateur pour que la couronne fasse un tour complet. Le bloc réducteur du moteur fléchisseur a un rapport de 231:1 et la transmission à l'arbre intermédiaire un rapport de 35:31, tandis que le renvoi d'angle a un rapport unitaire. Ainsi, l'arbre du moteur fléchisseur doit parcourir 8085° en rotation (environ 22 tours et demi) pour que l'axe de flexion-extension tourne de 31°.

Du fait du rapport unitaire de la transmission par renvoi d'angle, le rapport du couplage mécanique entre le premier et le second degré de liberté est unitaire. Cela signifie qu'une rotation d'un quart de tour autour de l'axe de prono-supination entraîne une rotation d'un quart de tour autour de l'axe de flexion-extension.

### Actionnement découplé

Il est possible de produire un mouvement de prono-supination pur, c'est-à-dire découplé du mouvement de flexion-extension, par la rotation simultanée des deux moteurs à des vitesses juidicieusement choisies. Par exemple, la rotation du moteur fléchisseur peut être réglée pour entraîner une flexion qui annule exactement le mouvement d'extension induit par le moteur rotateur lorsque celui-ci entraîne une pronation. Pour obtenir une telle annulation, la vitesse de rotation de l'arbre intermédiaire doit être opposée à la vitesse de rotation de la couronne divisée par le rapport de couplage.

### Limites articulaires

Le mécanisme de transmission de ce poignet bi-articulé a l'avantage de permettre la rotation continue en prono-supination. Cependant, la plage articulaire réelle de ce degré de liberté est contrainte par la nécessité d'acheminer des câbles jusqu'au connecteur coaxial sur lequel se monte la main. Pour ce faire, un orifice a été aménagé dans la chappe qui maintient les arbres et engrenages, par lequel quatre fils peuvent être enfilés. Lors d'un mouvement de pronation ou supination, ceux-ci s'enroulent autour de l'arbre intermédiaire, sous l'engrenage spiro-conique. La longueur totale des fils est choisie de telle sorte que l'articulation peut parcourir 360° de chaque côté de son angle zéro (un tour complet en pronation comme en supination).

Pour le second degré de liberté, les limites articulaires sont indépendantes de l'angle articulaire en prono-supination et permettent de parcourir environ 60° en flexion comme en extension.

## Étalonnage

Du fait de la vaste plage d'angles articulaires possibles en prono-supination, l'étalonnage du premier degré de liberté ne peut pas se faire à l'aide d'une butée située à un angle connu. En effet, suivant une telle approche, les angles sont nécéssairement considérés à 2π près. Par exemple, que l'angle de départ soit de 90° en supination ou de 270° en pronation, la rotation pour atteindre physiquement la butée serait la même. Sans la possibilité d'identifier si un tour complet avait été précédemment effectué par le poignet, cette limite rendrait l'étalonnage ambigu.

Pour contourner cet obstacle, le programme SAM « externalise » le stockage persistent des angles articulaires du poignet, sous la forme d'un fichier
dans la mémoire embarquée de la carte RPi, au chemin `/opt/twoDofWristEncoderValues.txt`. Ce fichier contient exactement deux lignes, dans lesquelles sont écrites les valeurs des dernières mesures des encodeurs du moteur rotateur et du moteur fléchisseur (dans cet ordre). Tant qu'au moins un des moteurs est en mouvement, les valeurs qui y sont écrites sont mises à jour à partir des mesures retournées par les encodeurs. Ce fichier permet à ces informations angulaires de persister entre deux allumages de la prothèse, étant donné que la mémoire de la RoboClaw est réinitialisée si elle est éteinte. Le contenu du fichier est lu uniquement durant la procédure d'étalonnage, pour en extraire les précédentes mesures des encodeurs et ramener les articulations à leur « vrai » angle zéro.

## Branchements et sens de rotation

Le branchement d'un moteur à la RoboClaw requiert 6 fils :

  * 2 pour l'alimentation du moteur
  * 2 pour l'alimentation encodeur
  * 2 pour le signal de l'encodeur

En effet, seuls 4 fils sont utiles parmi les 10 qui forment la nappe sortant de l'encodeur. Suivant la numérotation indiquée sur l'illustration plus bas, ils correspondent aux fonctions suivantes :

  * Fil 2 : pôle positif de l'alimentation
  * Fil 3 : masse
  * Fil 6 : signal "Channel A", à brancher sur une broche EN- de la RoboClaw
  * Fil 8 : signal "Channel B", à brancher sur une broche EN+

![Numérotation des fils de la nappe de l'encodeur](/doc/img/MaxonEncoderWiring.png)

Contrairement aux autres, les fils correspondant à l'alimentation du moteur sont intervertibles. Cependant, il est préférable de choisir leur polarité de façon à ce que le sens des commandes motrices en boucle ouverte corresponde au sens de mesure de l'encodeur (*i.e.* cette mesure augmente pendant une commande `forward()`). Ici, le moteur rotateur a son pôle positif relié à la borne M1A et la mesure de son encodeur augmente lors d'un mouvement de [@SM] supination. Le moteur fléchisseur, quant à lui, a son pôle positif relié à la borne M2B et la mesure de son encodeur augmente lors d'un mouvement de [@SM] flexion. Cela implique que le sens de l'encodeur du moteur rotateur est opposé au sens de rotation autour de l'axe Z tel que défini dans le repère de référence.

## Structure logicielle

Au sein du programme SAM, les fichiers implémentant les fonctionnalités liées à ce poignet à deux articulations sont rassemblés dans le dossier `/src/components/internal/actuators/twoDofWrist/`. Ils se divisent en deux paires de fichiers source (`.cpp`) et en-tête (`.h`), chacune jouant deux rôles distincts. La première paire, nommée `wristActuators`, implémente dans l'espace de nommage `TwoDofWrist` deux classes dérivées de `Actuator` qui gèrent la communication avec la RoboClaw : `Pronosup` et `Flexor`. Ces classes rassemblent les paramètres du correcteur PID, les limites angulaires, les rapports de réduction et la résolution des encodeurs. À son échelle, chacune de ces classes est agnostique vis-à-vis de l'autre et ne tient pas compte du couplage articulaire. Par conséquent, dans le cas du moteur fléchisseur, la mesure de son seul encodeur ne suffit pas à calculer la position angulaire réelle de l'articulation de flexion-extension. En l'occurrence, l'appel à la méthode `pos()` ne retourne que la valeur correspondant à la rotation de l'axe intermédiaire, sur lequel est monté le premier engrenage spiro-conique. Par mesure de sécurité, les classes de `TwoDofWrist` implémentent aussi des surcharges des méthodes `calibrate()` et `set_velocity_safe()` afin qu'elle retournent un message d'avertissement plutôt que de mettre les moteurs en mouvement. En effet, étant donné que ces méthodes restent toujours accessibles depuis l'interface par menus, il est préférable de les désactiver pour éviter toute situation dangereuse produite par un mouvement ne tenant pas compte du couplage articulaire.

La seconde paire de fichiers, nommée `wristController`, implémente la classe `TwoDofWristController`  qui joue le rôle de contrôleur pour découpler les deux articulations. Cette classe dérivée de `ThreadedLoop` admet comme attributs deux pointeurs référençant une instance de `Pronosup` et une instance de `Flexor`, et offre plusieurs méthodes permettant la commande simultanée des deux actionneurs, que ce soit en boucle ouverte ou fermée. En particulier, l'une d'elles prend en arguments les vitesses *articulaires* désirées, et détermine (puis transmet) les commandes *motrices* correspondantes à partir de la mise en équation du couplage articulaire. Ce contrôleur assure aussi le respect des limites angulaires en flexion-extension, étant donné que l'objet `Flexor` ignore la part de rotation induite par l'activité du moteur rotateur. Pour prévenir le dépassement de ces limites, une boucle s'exécute en arrière-plan tant qu'au moins un des deux moteurs est actif, et calcule périodiquement (à 10Hz) l'angle réel de flexion-extension à partir des mesures des deux encodeurs. Si cet angle atteint ou dépasse une limite articulaire, les moteurs sont arrêtés et la boucle s'interrompt. De plus, avant l'envoi de commandes motrices en vitesse, le contrôleur ne les transmet aux actionneurs que si elles sont compatibles avec l'angle de flexion-extension actuel.

### Initialisation

De même que pour les autres actionneurs, la création des objets correspondants à ce poignet à deux articulations a lieu lors de l'initialisation du programme, dans le fichier `sam.cpp`. Dans l'architecture du programme SAM, une instance de la classe `Joints` joue le rôle de conteneur des actionneurs disponibles. Dans son constructeur, une instance de chacune des deux classes de `TwoDofWrist` est créée si une RoboClaw à l'adresse correspondante est détectée. L'attribut `wrist_pronation` de ce conteneur référence l'instance de `Pronosup` tandis que son attribut `wrist_flexion` référence l'instance de `Flexor`. L'initialisation se poursuit ensuite par la création d'une instance de `TwoDoFWristController`, en passant à son constructeur les instances de `Pronosup` et `Flexor` qui viennent d'être créées. Cet objet est lui aussi référencé par un attribut du conteneur, nommé `twoDofWrist`.

### Sens de rotation

Au niveau du contrôleur, les attributs et arguments correspondant à des vitesses de rotation expriment par convention des vitesses *articulaires* suivant les sens de rotation correspondant au *repère de référence*. Ainsi, [@SM] la valeur de l'attribut `pronosupVel_` est opposée à celle transmise en argument de `pronosup_->set_velocity()` . Ces oppositions de signe sont prises en compte dans les fonctions `setVelocities()` et `updateJointPos()`, 

### Effet de bord lié au typage

*[Lecture optionnelle]*

Afin d'éviter toute ambiguité dans le contrôle, le conteneur de type `Joints` n'admet qu'un attribut par degré de liberté. Dans le cas des articulations pouvant reposer sur différents actionneurs selon le prototype, ce comportement est permis par le polymorphisme du type `Actuator`. Par exemple, trois dispositifs existent pour opérer la flexion-extension de coude, chacun disposant de sa propre classe pour l'interfaçage *via* une RoboClaw : `CustomElbow`, `ElbowCybathlon` et `HosmerElbow`. Comme toutes ces classes dérivent de `Actuator`, l'attribut `elbow_flexion` du conteneur est un pointeur vers un objet `Actuator`, par lequel peut être référencée une instance de n'importe laquelle de ces trois classes.

Avant l'ajout des composants logiciels liés à ce nouveau poignet bi-articulé (05/24), les attributs `wrist_pronation` et `wrist_flexion` de la classe `Joints` étaient déclarés comme `unique_ptr<Actuator>`. Or cette variété de pointeur ne permettrait pas aux instances de `Pronosup` et `Flexor` d'être référencées simultanément par le conteneur `Joints` et l'objet `WristController`. Pour s'affranchir de cette limite, il a été décidé de modifier le type de ces attributs, qui sont désormais déclarés comme `shared_ptr<Actuator>`.

Cette modification de type a provoqué un effet de bord notable lié aux appels à la fonction `check_ptr()` dans les constructeurs des sous-programmes de contrôle. Ces appels ont pour rôle de vérifier la disponibilité des composants requis par ces sous-programmes, de façon à exclure ceux qui ne seraient pas opérationnels du fait de composants manquants. Habituellement, tous les composants concernés (actionneurs, capteurs, éléments d'interaction avec l'utilisateur) étaient énumérés comme les arguments d'un unique appel à `check_ptr()`. Or, un tel appel n'est valide que si tous les arguments sont des pointeurs de même variété (soit `unique_ptr`, soit `shared_ptr`, mais pas un mélange des deux). Par conséquent, il a fallu modifier les constructeurs de (presque) tous les sous-programmes requerrant l'une ou l'autre des articulations de poignet, afin de séparer la vérification des composants en deux appels à `check_ptr()`, un pour chaque variété de pointeur. Par exemple, dans `optiCCC.cpp` :

```cpp
if (!(check_ptr(robot_->joints.wrist_pronation) &&  // Argument shared_ptr
      check_ptr(robot_->joints.wrist_flexion,       // Arguments unique_ptr
                robot_->sensors.optitrack))) {
        throw std::runtime_error("Opti CCC is missing components");
    }
```
