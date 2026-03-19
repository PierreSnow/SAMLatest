# Commande de servomoteur avec une broche GPIO

## Principe

La commande de la plupart des petits servomoteurs (type modélisme) repose sur un signal par « modulation de largeur d'impulsion » (*Pulse Width Modulation*, PWM). En guise de signal de commande, l'unité de contrôle intégrée au servomoteur attend un signal périodique prenant la forme d'une impulsion rectangulaire. C'est la « largeur » de cette impulsion (c'est-à-dire la durée pendant laquelle le signal est à l'état haut) qui va déterminer la consigne angulaire reçue par le servomoteur. D'ordinaire, la largeur d'impulsion doit être comprise entre 500µs et 2500µs pour correspondre à une consigne valide. La conversion d'une consigne angulaire en une largeur d'impulsion suit une relation affine, qui constitue une bijection entre l'intervalle des largeurs d'impulsion valides et l'intervalle des consignes angulaires valides.

À l'inverse, la période du signal de commande n'a aucune importance sur la consigne reçue. Pour des raisons évidentes, il est toutefois nécessaire que cette période soit plus longue que la largeur d'impulsion maximale admise par le servomoteur. En pratique, il est recommandé d'utiliser un signal de commande d'une fréquence comprise entre 50 et 200Hz. Pour générer ce signal à impulsion rectangulaire avec la carte RPi et le programme SAM, on utilise une broche GPIO, dont l'état haut correspond à une tension de 3.3V.

## Branchement

* Masse commune entre RPi et servomoteur
* VCC branché au 3.3V 
  * Soit celui de la RPi (broches 1 et 17 du bloc d'extension)
  * Soit celui du Traco
* SIG sur une broche GPIO, de préférence libre 
  * Pour choisir laquelle, voir le [tableau](https://gitlab.isir.upmc.fr/team-sam/SAM/-/blob/dev-sebastien/doc/FR/PinSummaryTable_FR.md)
  * Les ports correspondant aux boutons ou DIP 9-12 peuvent aussi être réaffectées pour faciliter les branchements sur le *shield*

## Dans le programme SAM

Dans le répertoire `src/components/internal/actuators/servo/`, les fichiers `servo.h` et `servo.cpp` implémentent trois classes accessible au sein de l'espace de nommage `Servo` :

* la classe abstraite `BaseServo`, qui implémente les attributs et méthodes relatifs à la conversion entre position angulaire et largeur d'impulsion
* la classe `ServoGPIO`, dérivée de `BaseServo` et `ThreadedLoop`, qui gère la génération périodique d'une impulsion rectangulaire grâce à une boucle et un objet `GPIO` 
* la classe `ServoPWM`, dérivée de `BaseServo`, qui est une tentative infructueuse pour générer le signal de commande à l'aide des fonctions *PWM* bas niveau de la carte RPi, accessibles avec la librairie `bcm2835` 

Vis-à-vis de cette dernière classe, la limite rencontrée concerne l'horloge liée aux broches *PWM*, qui ne peut pas (avec ce matériel et cette version de la librairie) être ralentie jusqu'à une fréquence inférieure à 200Hz (voir [cet exemple](https://www.airspayce.com/mikem/bcm2835/pwm_8c-example.html) et cette [liste de valeurs](https://github.com/matthiasbock/bcm2835/blob/master/src/bcm2835.h#L737)). La suite de ce document décrit donc l'utilisation et le fonctionnement de la classe `ServoGPIO` uniquement.

### Généralités

Cette classe utilise les fonctionnalités de deux classes communément employées dans le programme SAM. D'une part, un objet de type `GPIO` (similaire à ceux lisant l'état des boutons ou activant le buzzer) assure la commutation de l'état de la broche GPIO à laquelle est connecté le servomoteur (*via* la librairie `bcm2835`). D'autre part, l'héritage de la classe `ThreadedLoop` permet l'exécution en arrière-plan d'une boucle (de fréquence 50Hz typiquement) pour générer une impulsion rectangulaire de façon répétée. La durée entre la commutation de l'état bas vers l'état haut puis *vice versa*, est réglée à partir de l'horloge du système embarqué, de façon à correspondre à la consigne actuelle. Cette horloge ainsi que l'exécution du programme SAM sont assez performantes pour moduler la largeur d'impulsion avec une résolution au moins aussi bonne que 10μs.

### Déclarer et construire l'objet

Deux approches sont possibles, qui se distinguent plus par leurs « philosophies » respectives que par les enjeux techniques.

#### Option A : déclarer comme composant du robot

Si l'on considère que le servomoteur doit être traité comme le sont les autres actionneurs du robot, il convient de le déclarer comme composant à part entière, c'est-à-dire accessible par tous les sous-programmes de contrôle *via* l'objet `robot_` de type `SAM::Components`.

* Dans `sam.h`
  * Dans les dépendances, ajouter `#include "components/internal/actuators/servo/servo.h"`
  * Dans les attributs publics de `SAM::Joints`, déclarer un objet `std::unique_ptr<Servo::ServoGPIO> servo;`
* Dans `sam.cpp`, dans le constructeur du conteneur `SAM::Joints`, construire l'objet avec `servo = Components::make_component<Servo::ServoGPIO>("servo", pin, 20.)` où `pin` est le numéro du port GPIO à affecter.

Naturellement, cette déclaration sous forme de pointeur requiert d'adapter la syntaxe en utilisant la flèche (par ex. `servo->setPosition(0.);`) plutôt que le point (par ex. `servo.setPosition(0.);`).

#### Option B : déclarer comme attribut d'un contrôle

Si l'on considère que l'existence du servomoteur n'est pertinente que pour un sous-programme de contrôle donné, il convient de le déclarer comme attribut de celui-ci. Par exemple, pour un hypothétique sous-programme `MyControl` :

* Dans `myControl.h`
  * Dans les dépendances, ajouter `#include "components/internal/actuators/servo/servo.h"`
  * Dans les attributs privés, déclarer un objet `Servo::ServoGPIO servo;`
* Dans `myControl.cpp`, dans le constructeur de `MyControl`, construire l'objet avec `servo = Servo::ServoGPIO(pin, 20.);`

#### Ordre d'affectation

Quelle que soit l'option choisie pour déclarer et construire l'objet de type `ServoGPIO`, le principal effet de bord auquel il est exposé concerne la réaffectation *a posteriori* du port GPIO. En effet, le programme SAM n'intègre aucune sécurité ou restriction quant à la construction de plusieurs objets `GPIO` associés au même port. En pratique, l'objet `GPIO` construit en dernier aura la priorité (voire l'exclusivité) pour interagir réellement avec le matériel.

Concernant le cas présent, la séquence d'initialisation du programme SAM a un impact fort sur l'ordre d'affectation des ports GPIO :

* Objets liés à la classe `SAM::Components`
  * (Capteurs)
  * Actionneurs
  * Interrupteurs DIP
  * Boutons
  * Buzzers
* Objets liés aux sous-programmes de contrôle

Ainsi, avec l'option A, l'objet `servo` est déclaré tôt dans la séquence. Et si un développeur peu vigilant réutilise, dans un sous-programme de contrôle par exemple, le même port GPIO pour un composant différent, l'objet `servo` deviendra inopérant (même si aucune erreur visible ne se produit).

À l'inverse, avec l'option B, l'objet `servo` est déclaré tard dans la séquence. Il s'agit alors d'être attentif lors du choix du port GPIO à utiliser, de façon à ne pas rendre inopérant un autre composant du robot.

### Configurer les plages de valeurs

Pour tenir compte de la variété des servomoteurs utilisant ce principe de commande, deux méthodes permettent de configurer l'intervalle des valeurs de largeur d'impulsion, ainsi que l'intervalle des consignes angulaires correspondantes. Par défaut, un objet de type `ServoGPIO` est configuré pour des largeurs d'impulsion allant de 1000 à 2000µs, associées à des consignes angulaires allant de 0 à 180°. À titre d'exemple, une configuration pour un servomoteur admettant des largeurs d'impulsion allant de 500 à 2500µs, et avec un intervalle de consignes angulaires centré sur 0° :

```cpp
servo.setPulseRange(500, 2500);
servo.setPositionRange(-90., 90.);
```

Les plages de valeurs ainsi configurées déterminent la relation affine avec laquelle une consigne angulaire est convertie en une largeur d'impulsion. Il est à noter que l'implémentation actuelle interdit de configurer un intervalle de consignes angulaires plus large que 180°. Mais c'est une restriction arbitraire qu'il est aisé de retirer en cas de besoin.

### Envoyer des commandes motrices

Dans les faits, l'envoi de commande motrice se fait en continu par la boucle s'exécutant en arrière-plan. Tant que le signal de commande présente la même largeur d'impulsion, le servomoteur reçoit la même consigne ; et s'il a déjà atteint cette consigne, il maintient sa position. Pour changer de consigne angulaire, la classe `ServoGPIO` expose la méthode `setPosition()` et assure ensuite la mise à jour de la valeur de l'attribut `currentPulseWidth_`

```cpp
servo.setPosition(10.);
```

L'argument de cette méthode est à exprimer en degrés. Si sa valeur est hors de l'intervalle des consignes angulaires, c'est la valeur de la borne angulaire la plus proche qui est prise en compte à la place. Après un appel de cette méthode, la mise à jour de la valeur de `currentPulseWidth_` est répercutée de manière transparente par la boucle d'arrière-plan sur le délai entre la bascule vers l'état haut et la bascule vers l'état bas.