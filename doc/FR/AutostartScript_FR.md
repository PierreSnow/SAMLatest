# Démarrage automatique de SAM

## Exécuter un script à l'allumage de la carte RPi

Il est possible d'ajouter une étape à la séquence d'initialisation du système Raspbian opéré par la carte RPi, qui s'exécute automatiquement après l'allumage de la carte (_post-boot_). Cette étape prend la forme d'un script, à placer dans le dossier `/etc/init.d/` du système de fichiers de la carte RPi, où sont déjà présents plusieurs autres fichiers s'exécutant eux aussi après l'allumage. Le fichier ajouté doit avoir un nom commençant par `S` suivi d'un nombre à 2 chiffres (supérieur à 50 pour éviter des « collisions » liées aux priorités d'exécution). Par exemple : `S99sam`. C'est un script _shell_ mais le nom de fichier ne doit pas comporter l'extension `.sh`.

De même que pour l'exécutable `sam` généré par VSCode, le déploiement de ce fichier depuis l'ordinateur vers la carte RPi se fait _via_ la connexion WiFi, avec la commande : 

```sh
scp S99sam root@10.0.0.1:/etc/init.d
```

Une fois le fichier copié, il doit également avoir des permissions autorisant son exécution. Tandis que la commande précédente était exécutée sur l'ordinateur, il est cette fois nécessaire de se connecter à la carte RPi en SSH pour y exécuter la commande :

```sh
chmod a+x /etc/init.d/S99sam 
```

`a+x` signifie que pour tous les utilisateurs (`a`), la permission d'exécution (`x`) est ajoutée (`+`) aux permissions existantes.

Le but premier de ce script est d'appeler le programme SAM **à chaque fois** que la carte RPi est allumée. Celui-ci s'exécute alors en arrière-plan, plutôt que d'être lié à un terminal fournissant entrée et sortie textuelles. Or, il n'est pas souhaitable que SAM continue de fonctionner indéfiniment à chaque allumage de la carte ! En effet, même si elle n'empêche pas d'ouvrir en parallèle une liaison SSH avec la carte, l'exécution d'une instance de SAM en arrière-plan « monopolise » l'accès aux composants et périphériques du prototype. De plus, sans interface en ligne de commande, il est moins aisé de mettre fin (proprement) à cette exécution en arrière-plan.

Il faut donc un moyen d'**inhiber sélectivement** cette exécution, c'est-à-dire permettre au programme SAM en arrière-plan de s'arrêter de lui-même lorsque cela est nécessaire. Il est également impératif que ce mécanisme d'inhibition n'empêche pas le programme de fonctionner normalement lorsqu'il est appelé _via_ SSH avec la commande `./sam`. Pour satisfaire ces exigences, le démarrage automatique de SAM repose sur trois fonctionnalités décrites dans les sections suivantes.

## Ajouter un paramètre d'entrée pour identifier l'origine de l'appel

En premier lieu, pour que le programme SAM puisse distinguer les appels _post-boot_ des appels depuis un terminal, le script lui transmet le paramètre "99" :

```sh
/opt/sam 99
```

Cette valeur de paramètre a été choisie arbitrairement, avant tout pour qu'une saisie accidentelle soit peu probable. Au sein du programme SAM, un traitement des paramètres d'entrée est réalisé dans le `main()`, après l'allocation de mémoire et avant l'instanciation de l'objet `SAManager`. Ce traitement considère à la fois le nombre et le contenu des paramètres pour identifier si le programme a été appelé depuis le script exécuté à l'allumage de la carte. Le booléen `calledPostBoot`, qui exprime l'issue de cette identification, est vrai si et seulement si le programme est appelé avec **exactement** un paramètre et que celui-ci commence par les deux caractères `99`. Il est évident qu'on peut aisément « tromper », à des fins de test par exemple, cette identification en appelant le programme depuis un terminal avec la commande :

```sh
./sam 99
```

## Vérifier l'état d'un interrupteur pour confirmer le démarrage automatique

En second lieu, pour qu'un utilisateur puisse indiquer, **sans être connecté à la carte**, si le démarrage automatique doit être inhibé, le programme vérifie l'état d'un interrupteur physique. Cette vérification se fait en lisant l'état d'un objet `GPIO` pour le port qui nous intéresse (voir [Tableau de connexion](PinSummaryTable_FR.md)). En particulier, cette méthode donne accès aux positions des 8 interrupteurs DIP (également appelé cavaliers ou _jumper switches_) montés sur le _shield_. Il est à noter que, du fait du comportement _pull up_ des ports GPIO, la position OFF d'un interrupteur DIP correspond au niveau HIGH du port lorsqu'il est lu au sein du programme SAM. Pour que cette lecture d'état se fasse dès la phase de démarrage du programme (première partie de la méthode `SAManager.run()`), il est nécessaire que l'instanciation des composants du robot (`_robot = std::make_shared<SAM::Components>();`) ait déjà eu lieu. Il est donc toujours nécessaire de patienter au moins une quinzaine de secondes après l'allumage de la carte avant que le programme détermine s'il doit s'arrêter de lui-même ou poursuivre son exécution.

## Vérifier l'état d'un interrupteur pour lancer un sous-programme après l'initialisation de SAM

Dans le cas où SAM a démarré automatiquement, il s'exécute en arrière-plan, sans liaison SSH avec un ordinateur distant. De ce fait, il n'est pas possible de transmettre à SAM les commandes (textuelles) qui activent un sous-programme et déclenchent le démarrage d'une boucle de contrôle. Dans le prolongement du démarrage automatique, le programme doit donc être également capable de lancer automatiquement un sous-programme (_autostart_). La méthode `autostartItem()`, appelée à la fin de la phase de démarrage de SAM, intervient pour remplacer ces commandes. Cependant, elle ne peut que _tenter_ de lancer un sous-programme, car en fonction des périphériques et appareils qui sont détectés à l'initialisation, tous ne seront pas disponibles dans le menu principal de SAM.

Pour ce faire, cette méthode prend en compte en premier lieu l'origine de l'appel au programme SAM. Le lancement d'un sous-programme est nécessaire si c'est un appel _post-boot_, mais optionnel si c'est un appel _via_ SSH. Ensuite, elle vérifie l'état d'un interrupteur pour confirmer qu'on attend effectivement que SAM lance immédiatement un sous-programme. En cas de confirmation, elle parcourt une liste de sous-programmes, ordonnés par priorité décroissante, et lance le premier de cette liste qui est disponible dans le menu principal. La tentative de lancement échoue si aucun sous-programme de la liste n'est disponible. Enfin, selon l'issue de cette tentative, cette méthode détermine aussi si, dans la foulée, le programme SAM doit s'arrêter de lui-même ou poursuivre son exécution.

## Application à la prothèse Cybathlon

La mise en œuvre du démarrage automatique est conditionnée par les états de deux interrupteurs DIP :

  * Interrupteur 3 : confirmer le démarrage automatique de SAM après allumage de la carte (_post-boot_)
  * Interrupteur 2 : tenter de lancer un sous-programme une fois que SAM est initialisé (_autostart_)

Or, sur la prothèse Cybathlon, les interrupteurs DIP sont difficiles d'accès car situés sous la coque. Pour faciliter cette mise en œuvre, un seul et même interrupteur, accessible de l'extérieur, est utilisé pour ces deux fonctions. Il s'agit de l'interrupteur à deux positions situé à droite du « bracelet » de commande de la prothèse, et qui commandait auparavant le verrouillage (par logiciel) du coude. Cet interrupteur est associé à `btn1`, un des objets `GPIO` créés parmi les composants du robot lors de l'initialisation du programme.

> **NB :** son étiquettage sur le bracelet peut s'avérer trompeur ! Lorsque le curseur est du côté gravé COUDE ON, l'interrupteur est OFF.

Il est à noter que cette possibilité de déclencher le démarrage automatique à l'aide de `btn1` plutôt que les interrupteurs DIP ne se limite pas à la prothèse Cybathlon, étant donné que le même programme SAM est déployé sur tous les prototypes. Ainsi, sur les démonstrateurs pour la Fête de la Science, il est possible de s'épargner le démontage nécessaire pour basculer les interrupteurs DIP, en maintenant le bouton gauche appuyé pendant le démarrage.

## Cas de figure possibles

|  Cas  | _Post-boot_        | Interr 3 ou `btn1` | Interr 2 ou `btn1` | _Autostart_ réussi | État du programme      | Couleur        | Sortie |
|:-----:|:------------------:|:------------------:|:------------------:|:------------------:|:----------------------:|:--------------:|:------:|
| **A** | :x:                | Indifférent        | OFF                | N/A                | Menu principal         | :green_heart:  | 0      |
| **B** | :x:                | Indifférent        | ON                 | :x:                | Menu principal         | :purple_heart: | 3      |
| **C** | :x:                | Indifférent        | ON                 | :white_check_mark: | Sous-programme lancé   | :blue_heart:   | 2      |
| **D** | :white_check_mark: | OFF                | Indifférent        | N/A                | Arrêt                  | :heart:        | 1      |
| **E** | :white_check_mark: | ON                 | OFF                | N/A                | Arrêt                  | :yellow_heart: | 1      |
| **F** | :white_check_mark: | ON                 | ON                 | :x:                | Arrêt                  | :purple_heart: | 3      |
| **G** | :white_check_mark: | ON                 | ON                 | :white_check_mark: | Sous-programme lancé   | :blue_heart:   | 2      |

La valeur de sortie retournée par SAM lorsqu'il s'arrête est déterminée à partir du code suivant :

| Sortie | Signification                   | Couleur(s)             |
|:------:|:-------------------------------:|:----------------------:|
| **0**  | Démarrage nominal               | :green_heart:          |
| **1**  | Démarrage avorté                | :heart: :yellow_heart: |
| **2**  | _Autostart_ réussi              | :blue_heart:           |
| **3**  | _Autostart_ attendu mais échoué | :purple_heart:         |

## Tenter de relancer SAM en cas d'échec de l'_autostart_

Sur certains prototypes, il peut arriver qu'un _autostart_ échoue car des composants ne sont pas correctement détectés lors du premier démarrage de SAM (premier après l'allumage de la carte). En particulier, sur le prototype équipé du coude Hosmer, le rotateur du poignet n'est presque jamais détecté au premier appel de SAM. Par conséquent, dans le cas d'un démarrage _post-boot_ de SAM, le sous-programme `DemoFdS` est indisponible, ce qui provoque l'échec de l'autostart et l'arrêt immédiat du programme (cas de figure F).

En général, il suffit de quitter et relancer SAM pour résoudre ce problème de composant mal détecté. Mais relancer SAM manuellement est impossible en l'absence d'un ordinateur distant connecté à la carte RPi. Ainsi, pour que le démarrage automatique fonctionne jusqu'au bout malgré ce défaut de détection de composant, c'est le script `S99sam` qui doit se charger lui-même de relancer SAM en cas de besoin. Le script est donc construit autour d'une boucle qui répète les tentatives de lancement de SAM. Le script procède à une nouvelle tentative seulement si l'arrêt de SAM est dû à un échec d'_autostart_ (code de sortie 3) et que le nombre de tentatives n'a pas dépassé 5. De cette façon, le script ne répète pas les tentatives en cas de démarrage avorté (code de sortie 1), et ne boucle pas indéfiniment en cas d'échec systématique de l'_autostart_.

Une conséquence de l'emploi de cette structure dans le script est que ce dernier reste « actif » en arrière-plan tant que SAM est en fonctionnement. En effet, il est nécessaire que le programme s'arrête pour que son code de sortie soit récupéré et traité par le script. Or, ce dernier s'exécutant au cours de la phase d'allumage de la carte RPi, il est théoriquement possible que son exécution prolongée perturbe le lancement d'autres services indispensables au fonctionnement de la carte. Pour limiter ce risque, le nombre 99 dans le nom du script lui affecte le niveau de priorité le plus bas parmi ceux du dossier `/etc/init.d/`, mais il n'y a en principe *aucune garantie que cette précaution suffise*. Toutefois, à ce jour (novembre 2023), aucune conséquence n'a été observée dans le fonctionnement de la carte lorsque le script reste actif en arrière-plan. Il semblerait qu'on puisse s'y connecter via SSH et lancer d'autres programmes normalement.
