# Poignet à deux degrés de liberté couplés

## Contexte

Une des pistes pour l'extension des capacités motrices de la prothèse Cybathlon consiste à doter celle-ci d'un Degré de Liberté (DdL) supplémentaire : la flexion-extension de poignet. En 2021, un premier dispositif de poignet intégrant prono-supination et flexion-extension a été développé et temporairement installé sur la prothèse à des fins de test. Ce dispositif a l'avantage de mettre en mouvement chaque DdL de façon indépendante. Cependant, sa conception mécanique limite notablement les plages d'angles articulaires possibles. En particulier, le poignet ne peut pas dépasser 90° en pronation ou supination, ce qui complique le retournement des gobelets.

Pour s'affranchir de cette limite, un nouveau dispositif de poignet à deux degrés de liberté a été développé en 2023-24 par Pablo Nocito. Celui-ci a la particularité d'introduire un couplage mécanique entre les articulations. En effet, un des moteurs entraîne simultanément la prono-supination et la flexion-extension, tandis que l'autre n'entraîne que la flexion-extension. Par convention, ici on appellera ces actionneurs « moteur rotateur » et « moteur fléchisseur » respectivement.

## Mécanique

### Conventions

On considère la posture de référence suivante, correspondant à des angles articulaires nuls :

  * La main est verticale, pouce vers le haut (ni en pronation ni en supination)
  * La paume est tournée vers l'intérieur et dans le prolongement de l'avant-bras (ni en flexion ni en extension)

Vis-à-vis des éléments mécaniques du poignet, cette posture correspond à l'état suivant :

  * Axe de flexion-extension à la verticale, engrenage spiro-conique en haut
  * Bague de monture de la main coaxiale à la chappe cylindrique du poignet

Dans cette posture, le repère de référence est défini par la convention suivante :

  * Axe X horizontal et dans le prolongement de l'avant-bras, pointant vers l'avant
  * Axe Y horizontal et pointant vers la gauche
  * Axe Z vertical et pointant vers le haut

Il en résulte les sens de rotation suivants :

  * Vitesse angulaire autour de X positive en supination, négative en pronation
  * Vitesse angulaire autour de Z positive en flexion, négative en extension

### Actionnement et transmission

Ce dispositif de poignet bi-articulé est actionné par deux moteurs à courant continu Maxon alimentés en 12V (modèles DCX16L EB SL pour le moteur rotateur et DCX16S EB SL pour le moteur fléchisseur). Chaque moteur est associé à un bloc réducteur GPX16HP et muni d'un encodeur incrémental ENX16 EASY d'une résolution de 4096 pas par tour. En termes de séquence de rotations, le mécanisme produit d'abord la prono-supination (autour de X) puis la flexion-extension (autour de Z).

L'arbre de sortie du réducteur du moteur rotateur est muni d'une roue dentée entraînant une couronne à denture intérieure, coaxiale à X. C'est cette roue dentée qui réalise le mouvement de prono-supination en rotation continue (*i.e.* sans limite articulaire), et fait également pivoter l'arbre de la flexion-extension.

L'arbre de sortie du réducteur du moteur fléchisseur est muni d'une roue dentée entraînant un arbre intermédiaire coaxial à X et traversant l'intérieur de la couronne dentée. À son extrémité distale, cet arbre entraîne un système de deux engrenages spiro-coniques assurant le renvoi d'angle pour réaliser la rotation autour de Z (flexion-extension).

Lorsque le moteur rotateur tourne mais que le moteur fléchisseur reste immobile, la couronne est mise en mouvement par rapport à l'arbre intermédiaire, sur lequel est monté le premier engrenage spiro-conique. Or, l'arbre de flexion-extension, sur lequel est monté le second engrenage perpendiculairement à l'arbre intermédiaire, est lié à la couronne. Par conséquent, le mouvement de cette dernière produit une rotation du second engrenage spiro-conique autour du premier, c'est-à-dire un mouvement de flexion-extension. Vis-à-vis des sens de rotation, la supination est couplée à la flexion, tandis que la pronation est couplée à l'extension.

### Réduction

*N.B. : Les rapports numériques indiqués ici sont exprimés en valeur absolue et en réduction (tours en entrée notés à droite, tours en sortie notés à gauche)*

Le rapport du bloc réducteur du moteur rotateur est de 5175:247, tandis que celui entre la roue dentée et la couronne est de 8:1. Le bloc réducteur du moteur fléchisseur a un rapport de 300564:1300 et la transmission à l'arbre intermédiaire un rapport de 35:31, tandis que le renvoi d'angle a un rapport unitaire.

Du fait du rapport unitaire de la transmission par renvoi d'angle, le rapport du couplage mécanique entre le premier et le second DdL est unitaire. Cela signifie qu'une rotation d'un quart de tour autour de l'axe de prono-supination entraîne une rotation d'un quart de tour autour de l'axe de flexion-extension.

### Actionnement découplé

Il est possible de produire un mouvement de prono-supination pur, c'est-à-dire découplé du mouvement de flexion-extension, par la mise en rotation simultanée des deux moteurs à des vitesses juidicieusement choisies. Par exemple, la rotation du moteur fléchisseur peut être réglée pour entraîner une flexion qui annule exactement le mouvement d'extension induit par le moteur rotateur lorsque celui-ci entraîne une pronation. Pour obtenir une telle annulation, la vitesse de rotation de l'arbre intermédiaire doit être l'opposée de la vitesse de rotation de la couronne divisée par le rapport de couplage.

### Limites articulaires

[TODO]

Le mécanisme de transmission de ce poignet bi-articulé a l'avantage de permettre la rotation continue en prono-supination. Cependant, la plage articulaire réelle de ce DdL est contrainte par la nécessité d'acheminer des câbles jusqu'au connecteur coaxial sur lequel se monte la main. Pour ce faire, un orifice a été aménagé dans la chappe qui maintient les arbres et engrenages, par lequel quatre fils peuvent être enfilés. Lors d'un mouvement de pronation ou supination, ceux-ci s'enroulent autour de l'arbre intermédiaire, sous l'engrenage spiro-conique. La longueur totale des fils est choisie de telle sorte que l'articulation peut parcourir 180° de chaque côté de son angle zéro (un demi-tour en pronation comme en supination).

Pour le second DdL, les limites articulaires sont indépendantes de l'angle articulaire en prono-supination et permettent de parcourir environ 50° en flexion comme en extension.

## Étalonnage

[@SM]

## Branchements

### Moteurs et encodeurs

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

Contrairement aux autres, les fils correspondant à l'alimentation du moteur sont intervertibles. Cependant, il est préférable de choisir leur polarité de façon à ce que le sens des commandes motrices en boucle ouverte corresponde au sens de mesure de l'encodeur (*i.e.* cette mesure augmente pendant une commande `forward()`). Ici, le moteur rotateur a son pôle positif relié à la borne M1A et la mesure de son encodeur augmente lors d'un mouvement de pronation. Le moteur fléchisseur, quant à lui, a son pôle positif relié à la borne M2A et la mesure de son encodeur augmente lors d'un mouvement de flexion.

### Connecteur coaxial

À l'extrémité distale du poignet est monté un dispositif de fixation de main prothétique conforme au standard *Quick Disconnect Wrist* (plus de détails [ici](/doc/FR/WristConnector_FR.md)). Les quatre pôles du connecteur coaxial situé en son centre doivent être reliés électriquement à la batterie alimentant la main d'une part, aux sorties analogiques de la *shield* d'autre part. Ainsi, la liaison électrique entre l'avant-bras et le connecteur coaxial doit « traverser » le poignet sans obstruer les rotations de celui-ci, ni risquer d'être interrompue (par exemple en cas de déchirure d'un fil).

Au sein du mécanisme du poignet, cette liaison est assurée par une nappe de 4 fils et un connecteur tournant. Ce dernier repose sur un circuit imprimé en forme de disque percé, installé autour de l'arbre intermédiaire et lié à la couronne réalisant la prono-supination. Sa face proximale expose 4 pistes circulaires concentriques, tandis que sa face distale expose 4 points de contact connectés à ces pistes par des *vias*. Contre sa face proximale, 4 contacts à ressorts fixés à la base du poignet sont maintenus en pression sur les pistes circulaires, assurant ainsi la continuité de la liaison électrique à 360° autour de l'axe de prono-supination. Le code couleur de la nappe reliant ces contacts à l'avant-bras est le suivant :

  * GND - Jaune
  * VCC - Vert
  * EMG1 - Bleu
  * EMG2 - Violet

**ATTENTION** - Ce code couleur est inversé pour la nappe à l'intérieur du poignet, reliant le connecteur coaxial à la face distale du connecteur tournant.

## Interface logicielle

Au sein du programme SAM, les fichiers implémentant les fonctionnalités liées à ce poignet à deux articulations sont rassemblés dans le dossier `/src/components/internal/actuators/twoDofWrist/`. Ils se divisent en deux paires de fichiers source (`.cpp`) et en-tête (`.h`), chacune jouant un rôle distinct. La première paire, nommée `wristActuators`, implémente dans l'espace de nommage `TwoDofWrist` deux classes dérivées de `Actuator` qui gèrent la communication avec la RoboClaw : `Pronosup` et `Flexor`. Ces classes rassemblent les paramètres du correcteur PID, les limites angulaires, les rapports de réduction et la résolution des encodeurs. À leur échelle, chacune de ces classes est agnostique vis-à-vis de l'autre et ne tient pas compte du couplage articulaire. Par conséquent, dans le cas du moteur fléchisseur, la mesure de son seul encodeur ne suffit pas à calculer la position angulaire réelle de l'articulation de flexion-extension. En l'occurrence, l'appel à la méthode `pos()` ne retourne que la valeur correspondant à la rotation de l'axe intermédiaire, sur lequel est monté le premier engrenage spiro-conique. Par mesure de sécurité, les classes de `wristActuators` implémentent aussi des surcharges des méthodes `calibrate()` et `set_velocity_safe()` afin qu'elle retournent un message d'avertissement plutôt que de mettre les moteurs en mouvement. En effet, étant donné que ces méthodes restent toujours accessibles depuis l'interface par menus, il est préférable de les désactiver pour éviter toute situation dangereuse produite par un mouvement ne tenant pas compte du couplage articulaire.

La seconde paire de fichiers, nommée `wristController`, implémente la classe `TwoDofWristController`  qui joue le rôle de contrôleur de haut niveau gérant implicitement le couplage articulaire. Cette classe dérivée de `ThreadedLoop` admet comme attributs deux pointeurs référençant une instance de `Pronosup` et une instance de `Flexor`, et offre plusieurs méthodes permettant la commande simultanée des deux actionneurs, que ce soit en boucle ouverte ou fermée. En particulier, l'une d'elles prend en arguments les vitesses *articulaires* désirées, et détermine (puis transmet) les commandes *motrices* correspondantes à partir de la mise en équation du couplage articulaire.

Ce contrôleur remplit également deux fonctions permettant le respect des limites angulaires, étant donné que l'objet `Flexor` n'a pas accès à la part de rotation induite par l'activité du moteur rotateur:

  * Avant leur envoi, vérifier la compatibilité des commandes motrices avec les angles articulaires actuels
  * Pendant un mouvement, arrêter la rotation d'une articulation lorsqu'elle dépasse un angle limite

### Initialisation

De même que pour les autres actionneurs, la création des objets correspondants à ce poignet à deux articulations a lieu lors de l'initialisation du programme, dans le fichier `sam.cpp`. Dans l'architecture du programme SAM, une instance de la classe `Joints` joue le rôle de conteneur des actionneurs disponibles. Dans son constructeur, une instance de chacune des deux classes de `wristActuators` est créée si une RoboClaw à l'adresse correspondante est détectée. L'attribut `wrist_pronation` de ce conteneur référence l'instance de `Pronosup` tandis que son attribut `wrist_flexion` référence l'instance de `Flexor`. L'initialisation se poursuit ensuite par la création d'une instance de `TwoDoFWristController`, en passant à son constructeur les instances de `Pronosup` et `Flexor` qui viennent d'être créées. Cet objet est lui aussi référencé par un attribut du conteneur, nommé `twoDofWrist`.

### Sens de rotation

Au niveau du contrôleur, les attributs et arguments correspondant à des positions et vitesses angulaires expriment par convention des grandeurs *articulaires* suivant les sens de rotation correspondant au repère de référence (énoncés dans la section *Conventions*). Les attributs `pronEncPos_` et `flexEncPos_`, quant à eux, expriment les mesures brutes issues des encodeurs. Étant donnés les sens de rotation des encodeurs (énoncés dans la section *Branchements*), il apparaît que l'orientation des grandeurs articulaires en prono-supination est opposée à celle de l'encodeur du moteur rotateur. Par conséquent, la valeur de l'attribut `pronosupVel_` doit être opposée à celle transmise en argument de `pronosup_->set_velocity()`. De plus, une commande `pronosup_->forward()` produit une pronation, c'est-à-dire une vitesse angulaire négative. Cette opposition d'orientation est prise en compte dans les méthodes `setVelocities()`, `setFeedForward()` et `updateJointPos()`.

### Immobilisation

Que ce soit en boucle ouverte ou fermée, la RoboClaw traduit toute commande de vitesse nulle par un « relâchement » de l'effort mécanique appliqué par le moteur. Or, contrairement à un rotateur de poignet prothétique, la transmission mise en œuvre ici est réversible. Ainsi, si une charge est appliquée sur le poignet (ne serait-ce que le poids de la main prothétique ou d'un objet porté) alors que ses moteurs sont relâchés, ses articulations sont susceptibles de bouger malgré l'absence de commande motrice. Afin de prévenir ces mouvements involontaires, les moteurs doivent donc continuer à appliquer un effort pour que les articulations demeurent immobiles. Un tel comportement, implémenté par la méthode `stopHere()`, est obtenu en transmettant une commande motrice de vitesse quasi-nulle (0.01 °/s). Cependant, du fait du jeu mécanique présent à différents stades de la transmission, l'articulation de flexion-extension peut toujours osciller légèrement lorsque les moteurs se maintiennent immobiles.

### Boucle et fil d'exécution en arrière-plan

À tout moment où au moins un moteur est actif, le contrôleur vérifie le respect des limites articulaires grâce à une boucle s'exécutant en arrière-plan dans un fil dédié. À chaque tour de boucle (à 10Hz), les angles articulaires réels sont calculés à partir des mesures des deux encodeurs. Si une articulation atteint ou dépasse sa limite angulaire, les vitesses des moteurs sont mises à jour de telle sorte que cette articulation prenne une vitesse nulle.

Or, tant que cette boucle est active, le fil d'arrière-plan qui l'exécute conserve la « possession » (*ownership*) exclusive du port série permettant la communication avec la RoboClaw, afin de calculer les angles articulaires en continu. Une conséquence de cette situation est qu'aucune interaction avec la RoboClaw n'est permise hors de la boucle, que ce soit pour lire les mesures des encodeurs ou envoyer des commandes motrices. Pour rendre possible une telle interaction, la boucle doit d'abord être arrêtée et le fil d'arrière-plan doit rejoindre le fil principal.

Plusieurs cas de figure sont à gérer :

  * Mise à jour des vitesses des moteurs lorsqu'une limite angulaire est atteinte : la méthode `setVelocities()` est appelée depuis la boucle, donc celle-ci n'a pas besoin d'être interrompue
  * Commandes motrices ou lecture des mesures d'encodeurs depuis un sous-programme externe ou le menu
    * Si la boucle est déjà active, elle doit être stoppée et les fils d'exécution doivent être joints
    * Si la boucle est inactive, il suffit de s'assurer que les fils d'exécution sont joints

### Effet de bord lié au typage

*[Lecture optionnelle]*

Afin d'éviter toute ambiguité dans le contrôle, le conteneur de type `Joints` n'admet qu'un attribut par DdL. Dans le cas d'articulations opérées par différents actionneurs selon le prototype, ce comportement est permis par le polymorphisme du type `Actuator`. Par exemple, trois dispositifs existent pour opérer la flexion-extension de coude, chacun disposant de sa propre classe pour l'interfaçage *via* une RoboClaw : `CustomElbow`, `ElbowCybathlon` et `HosmerElbow`. Comme toutes ces classes dérivent de `Actuator`, l'attribut `elbow_flexion` du conteneur est un pointeur vers un objet `Actuator`, par lequel peut être référencée une instance de n'importe laquelle de ces trois classes.

Avant l'ajout des composants logiciels liés à ce nouveau poignet bi-articulé (05/24), les attributs `wrist_pronation` et `wrist_flexion` de la classe `Joints` étaient déclarés comme `unique_ptr<Actuator>`. Or cette variété de pointeur ne permettrait pas aux instances de `Pronosup` et `Flexor` d'être référencées simultanément par le conteneur `Joints` et l'objet `TwoDofWristController`. Pour s'affranchir de cette limite, il a été décidé de modifier le type de ces attributs, qui sont désormais déclarés comme `shared_ptr<Actuator>`.

Cette modification de type a provoqué un effet de bord notable lié aux appels à la fonction `check_ptr()` dans les constructeurs des sous-programmes de contrôle. Ces appels ont pour rôle de vérifier la disponibilité des composants requis par ces sous-programmes, de façon à exclure ceux qui ne seraient pas opérationnels du fait de composants manquants. Habituellement, tous les composants concernés (actionneurs, capteurs, éléments d'interaction avec l'utilisateur) étaient énumérés comme les arguments d'un unique appel à `check_ptr()`. Or, un tel appel n'est valide que si tous les arguments sont des pointeurs de même variété (soit `unique_ptr`, soit `shared_ptr`, mais pas un mélange des deux). Par conséquent, il a fallu modifier les constructeurs de (presque) tous les sous-programmes requerrant l'une ou l'autre des articulations de poignet, afin de séparer la vérification des composants en deux appels à `check_ptr()`, un pour chaque variété de pointeur. Par exemple, dans `optiCCC.cpp` :

```cpp
if (!(check_ptr(robot_->joints.wrist_pronation) &&  // Argument shared_ptr
      check_ptr(robot_->joints.wrist_flexion,       // Arguments unique_ptr
                robot_->sensors.optitrack))) {
        throw std::runtime_error("Opti CCC is missing components");
    }
```
