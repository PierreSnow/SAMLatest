# Interagir avec un ordinateur distant

## Connexion SSH par le réseau sans fil

Une fois que la carte RPi a terminé sa phase de démarrage, elle génère automatiquement son propre réseau sans fil. Celui-ci peut mettre quelques dizaines de secondes avant d'être détectable, et a un nom commençant par `sam_` suivi de son adresse MAC. Une fois que l'ordinateur est connecté au réseau de la carte, il est possible, depuis un terminal, d'ouvrir une liaison SSH avec elle :

```sh
ssh root@10.0.0.1
```

Si un mot de passe est demandé :

`ISIR@xflr6`

Ce mot de passe est à la fois celui du réseau sans fil et celui de l'utilisateur `root` dans le système opéré par la carte. Si la liaison est correctement établie, le terminal devrait afficher l'invite de commande `#`, indiquant que le terminal accède désormais au *shell* de la carte RPi. À ce stade, il est possible de fermer la liaison SSH avec la commande `exit`. Le terminal reviendra alors au *shell* de l'ordinateur (invite de commande `$`).

Si jamais la connexion échoue pour des raisons de *fingerprint* ou de clé incorrecte, c'est probablement lié au fait que la précédente liaison SSH sur cette adresse était établie avec une autre carte. En effet, comme tous les prototypes partagent la même adresse IP, l'utilitaire SSH détecte une incohérence par rapport à la précédente connexion. Pour résoudre ce problème, il suffit de vider la mémoire des clés SSH sur cette adresse :

```sh
ssh-keygen -f ".ssh/known_hosts" -R "10.0.0.1"
```

## Transfert de fichier

La connexion au réseau sans fil de la carte RPi permet également le transfert de fichiers depuis ou vers un ordinateur distant, grâce à la commande `scp` (nom qui signifie "copy over SSH"). En principe, elle peut être exécutée depuis un *shell* de l'ordinateur distant ou du système embarqué. Cependant, étant donné qu'elle gère les deux sens possibles pour le transfert de fichier, il n'y a pas d'intérêt à l'exécuter depuis un *shell* du système embarqué *via* une liaison SSH. Ici, on se placera systématiquement du côté de l'ordinateur distant.

La commande `scp` exige deux arguments : le premier est la source du fichier à transférer, le second est sa destination. Cet ordre des arguments vaut pour les deux sens dans lequel le transfert peut s'effectuer. Pour les chemins de fichier sur l'ordinateur distant, on peut utiliser une expression relative (par rapport au dossier de travail actuel du *shell* où la commande est appelée) ou absolue (par rapport à la racine du système de fichiers). Pour les chemins de fichiers sur le système embarqué, il faut utiliser une expression absolue.

Pour un transfert depuis l'ordinateur distant vers le système embarqué :

```sh
scp chemin/vers/fichier/transmis root@10.0.0.1:/chemin/vers/destination
```

Pour un transfert depuis le système embarqué vers l'ordinateur distant :

```sh
scp root@10.0.0.1:/chemin/vers/fichier/transmis chemin/vers/destination
```

## Lancer le programme SAM

L'exécutable du programme SAM est toujours localisé dans le dossier `/opt` à la racine du système de fichiers. Pour y accéder :

```sh
cd /opt
```

Ensuite, depuis ce dossier, pour exécuter le programme :

```sh
./sam
```

Au lancement du programme, plusieurs lignes s'affichent pour indiquer les tentatives d'association (*bind*) avec différents composants *via* des *sockets* sur l'adresse locale `0.0.0.0`. Quand cette phase d'initialisation est terminée, le buzzer devrait émettre un court signal sonore, le bracelet de DEL devrait être allumé et le menu principal devrait s'afficher. Le terminal devrait également afficher l'invite de commande `>` plutôt que `#`.

Si le composant ou sous-programme qui vous intéresse n'est pas affiché dans le menu alors qu'il devrait, simplement fermer et relancer le programme SAM peut suffire à résoudre le problème (**peut** suffire, mais sans garantie !). Pour fermer le programme SAM depuis le menu principal :

```sh
exit
```

Une fois SAM fermé, l'invite `#` devrait réapparaître, indiquant le retour au *shell* de la carte RPi. Entrer la commande `./sam` de nouveau relance le programme SAM.

### Naviguer dans les menus

Quand le programme SAM est lancé sur un prototype depuis un ordinateur distant connecté en SSH, il propose une interface en ligne de commande reposant sur des menus pour donner accès aux fonctionnalités du prototype. Ces fonctionnalités prennent la forme de sous-programmes, divisés en deux catégories. D'une part, les sous-programmes de contrôle sont utilisés pour piloter le prototype selon un mode de contrôle donné, par l'exécution à fréquence fixe d'une boucle. Tous les sous-programmes de cette catégorie comportent un sous-menu proposant au minimum les commandes `start` et `stop`. D'autre part, les sous-programmes de composant sont utilisés pour configurer et dépanner les appareils et périphériques connectés au système embarqué. Les sous-programmes de cette catégorie peuvent comporter leur propre sous-menu, ou bien s'utiliser comme de simples commandes, avec ou sans paramètres.

À la racine de cette interface, le menu principal apparaît sur le terminal quand la phase d'initialisation est terminée. Il contient tous les sous-programmes (supposément) disponibles sur le protoype, selon les composants qui ont été détectés et correctement chargés lors de la phase d'initialisation. Il est à noter que le programme ne détecte pas vraiment le composant lui-même, mais plutôt la présence d'un élément matériel correspondant, tel qu'une carte RoboClaw avec un identifiant donné, ou un convertisseur numérique-analogique.

Depuis un menu, on accède aux sous-programmes qu'il contient en écrivant dans le terminal le code correspondant (visible dans la colonne de gauche du menu) puis en tapant sur Entrée. Si le sous-programme est une commande requerrant des paramètres, ceux-ci doivent être écrits après le code du sous-programme et séparés par des espaces, avant de taper sur Entrée. Si le sous-programme propose un sous-menu, celui-ci « s'ouvre », c'est-à-dire que s'affiche à la suite du terminal la liste des sous-programmes qu'il contient lui-même. La commande `exit` permet de revenir au menu précédent, sauf dans le cas du menu principal où elle ferme le programme.

### Liaison entre la main Taska et la carte embarquée

Pour déclencher des changements de posture de la main Taska depuis le programme SAM, la carte RPi lui envoie des commandes *via* une liaison Bluetooth. L'établissement de cette liaison dépend de deux éléments matériels : le dongle Taska doit être branché sur le bon port USB de la carte RPi, et l'antenne Bluetooth de la main Taska doit être allumée. Quand la main est alimentée, un voyant lumineux bleu sur le dos de la main indique l'état de l'antenne : s'il est éteint, alors l'antenne est éteinte et il sera impossible d'établir la liaison Bluetooth. Pour changer l'état de l'antenne, il faut rester appuyer pendant 2-3s sur le bouton du dos de la main, qui comporte une icône de main.

D'autre part, la liaison s'établit pendant la phase de d'initialisation du programme SAM : au milieu de diverses lignes relatives aux connexions avec les autres périphériques, une ligne indiquant que la main Taska est bien connectée devrait s'afficher sur le terminal pour confirmer l'établissement de la liaison Bluetooth. Une clôture de la liaison peut être provoquée par une extinction de la main ou de la carte RPi (si une batterie est retirée, par exemple) ou par une extinction de l'antenne Bluetooth de la main. Ainsi, lorsque le programme SAM est déjà en fonctionnement, il faut rester vigilant à ne pas maintenir appuyé par erreur le bouton de la main…

Il arrive aussi (surtout avec la main gauche) que la tentative de connexion échoue lors de la phase d'initialisation. Dans ce cas, la tentative peut être répétée depuis le sous-menu `taska`, accessible depuis le menu principal dès lors que le dongle a bien été detecté par le système embarqué. Depuis ce sous-menu, la commande `connect` associée au paramètre `0` (main droite) ou `1` (main gauche) permet de refaire une tentative de connexion. De plus, la commande `cc` permet de vérifier si la liaison est bien établie : elle retourne `1` en cas de connexion opérationnelle, `0` sinon.

## Interface HTML

En complément de l'interface par menus, l'interaction entre le programme SAM et un ordinateur distant peut se faire *via* une interface HTML dédiée, développée en JavaScript et accessible depuis un navigateur Web. Ce mode de communication requiert que l'ordinateur distant soit connecté au réseau sans fil généré par la carte RPi. Il repose sur le protocole MQTT, qui diffuse des messages sur le réseau local suivant le principe de publication-abonnement à des sujets (*topics*). En particulier, cette interface propose un onglet pour visualiser de façon dynamique et (à peu près) simultanée les mesures EMG réalisées par des électrodes, par exemple sur la prothèse Cybathlon. Pour ouvrir la liaison MQTT entre l'interface et le programme SAM, il suffit de cliquer sur le bouton « Connexion » de l'onglet *Accueil*. Après quelques secondes, si la liaison est correctement ouverte, l'indicateur coloré en haut à droite de la fenêtre passe au vert. Les fonctionnalités des autres onglets devraient alors être opérationnelles : température du processeur, tension de la batterie, actionneurs détectés, signaux EMG…
