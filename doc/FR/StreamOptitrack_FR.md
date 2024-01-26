# Transmission de données Optitrack à un prototype

## Principe

Nativement, le logiciel Motive est capable de transmettre des données Optitrack au programme SAM *via* le réseau WiFi généré par la carte RPi. Cette transmission s'appuie sur l'outil NatNet, qui diffuse les données de capture vers l'adresse IP du système hébergé par la carte, sur un port défini manuellement. Du côté de SAM, un *socket* UDP est attaché à ce port pour assurer la réception en continu. La diffusion des données de capture se fait à la même fréquence que Motive, généralement 60 ou 120Hz selon le modèle des caméras. Ces données sont regroupées par paquet, qui contient toutes les données de capture à transmettre, parmi celles calculées par Motive à un instant t.

## Réglages sur Motive 3

La diffusion de données est activable depuis le panneau de configuration correspondant, accessible en cliquant sur l'icône représentant des cercles concentriques en bas à droite de la fenêtre, ou dans *Edit* > *Settings* > Onglet *Streaming*. Pour que le panneau de configuration affiche les paramètres avancés, il est nécessaire de cliquer sur l'icône représentant trois points en haut à droite de l'onglet, puis de cocher l'option *Show Advanced*. Pour éviter les plantages lors de la configuration, il est recommandé de connecter l'ordinateur de capture au réseau WiFi du prototype **avant** d'exécuter Motive.

La documentation officielle de ces paramètres est accessible [ici](https://docs.optitrack.com/motive-ui-panes/settings/settings-streaming). Parmi ceux-ci, certains sont à régler comme suit pour permettre la transmission des données à SAM :

* *Enable* : ON (sans surprise)
* *Local Interface* : sélectionner l'adresse commençant par `10.0.0.`
* *Transmission Type* : sélectionner *Multicast*
* *Visual3D Compatible* : OFF
* *Data Port* : écrire `1511`
* *Multicast Interface* : écrire `10.0.0.1`
* *Multicast as Broadcast* : OFF
* *Socket Size* : conserver la valeur `1000000`

Parmi les autres paramètres, ceux relatifs aux objets (*rigid bodies*, *markers*, *skeletons*, *devices* etc.) et aux transformations géométriques (*Up Axis*, *Scale*) sont à définir en fonction de l'application envisagée. Les paramètres *Remote Trigger* et *Command Port* sont utiles pour des applications plus avancées, où Motive doit recevoir un signal pour déclencher un enregistrement. Le paramètre *Subject Prefix* affecte uniquement la manière dont sont étiquetés les marqueurs dans les paquets de données, ce qui ne devrait avoir aucune conséquence vis-à-vis de la plupart des applications.

![Réglages permettant la diffusion de données Optitrack vers SAM](/doc/img/OptitrackStreamingPane.png)

## Classe `OptiListener`

La réception des données diffusées par NatNet est assurée par une instance de la classe `OptiListener`, créée parmi les composants de SAM lors de la phase d'initialisation du programme. Depuis un sous-programme de contrôle, cet objet est accessible en tant que `robot_->sensors.optitrack`. Outre la réception, il se charge également d'extraire les données géométriques à partir des données brutes (octets) reçues, pour en faire des objets C++ manipulables dans le code. La façon basique de récupérer et lire le contenu du dernier paquet diffusé est la suivante :

```cpp
robot_->sensors.optitrack->update();
optitrack_data_t data = robot_->sensors.optitrack->get_last_data();
```

L'objet `data` est une `struct` dont les attributs contiennent les données géométriques relatives aux différents objets, elles-mêmes organisées dans des `struct`. Par exemple, pour accéder aux coordonnées de position et d'orientation d'un *rigid body* :

```cpp
float posX = data.rigidBodies[0].x;
float quatW = data.rigidBodies[0].qw;
```

Dans le cas où un *rigid body* ou marqueur étiqueté n'est plus capturé par Motive, ses coordonnées conservent les valeurs du dernier paquet où il était capturé, tandis que l'état de la capture est renseigné par des attributs booléens :

```cpp
bool isRBTracked = data.rigidBodies[0].bTrackingValid;
bool isLMTracked = data.labeledMarkers[0].bOccluded;
```

Outre son indice dans l'attribut `std::vector` où il est stocké, chaque objet (à l'exception des marqueurs non-étiquetés) se voit associer un identifiant, sous la forme d'un attribut entier ou d'une chaîne de caractères :

```cpp
int idRB = data.rigidBodies[0].ID;
int idLM = data.labeledMarkers[0].ID;
int idSkeleton = data.skeletons[0].skeletonID;
char* nameMarkerSet = data.markerSets[0].name
```

Il a cependant été constaté que les ID lisibles dans un paquet récupéré par l'`OptiListener` ne sont pas toujours conformes à celles définies manuellement dans Motive. Il est donc recommandé de vérifier manuellement la correspondance entre les étiquettes lues par SAM et les objets d'intérêt pour l'application envisagée.

## Dépannage

La circulation des paquets de données ne fonctionne que si le *socket* est ouvert sur la RPi, ce qui requiert que SAM soit en cours d'exécution. Pour vérifier que la transmission est opérationnelle, on peut utiliser un logiciel d'inspection de réseau tel que WireShark, et vérifier que les paquets circulent bien de l'adresse de l'ordinateur de capture à l'adresse `10.0.0.1` (celle de la RPi). Motive étant un logiciel capricieux, il se peut que la diffusion de données échoue même si tous les paramètres sont corrects. Dans ce cas, ne pas hésiter à tenter, dans l'ordre, de :

* Désactiver/réactiver la diffusion par NatNet (paramètre *Enable*)
* Fermer et relancer Motive
* Redémarrer l'ordinateur