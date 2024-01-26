# Mesures d'orientation d'un prototype

Que ce soit dans le cadre d'un protocole expérimental ou du fonctionnement d'un mode de contrôle (*e.g.* CCC), il existe plusieurs moyens de mesurer des orientations sur un prototype, de manière embarquée ou non. Les mesures d'orientation se font généralement au niveau de l'avant-bras, et sont réalisées par un capteur inertiel ou un dispositif de mesure optique (OptiTrack). Les capteurs inertiels utilisés sont intégrés à l'électronique embarquée, ou bien connectés par USB à la carte RPi. Le prototype à 4 DdL utilisait précédemment un capteur externe x-IMU fixé au bout de la coque avec un Velcro et connecté en USB avec la carte RPi. Puis à partir de sa version 0.76, le *shield* comporte un capteur BNO055, capable de fonctionner comme un capteur inertiel. Ce composant miniature est monté en surface, sur la face inférieure du *shield*. Il présente les avantages d'être très compact et de ne pas requérir de connectique ou de carte électronique supplémentaire.

## Modélisation

On considère la posture de référence suivante, correspondant à des angles articulaires nuls :

  * l'avant-bras est horizontal
  * la main est verticale (ni en pronation ni en supination)
  * la paume est tournée vers l'intérieur et dans le prolongement de l'avant-bras (ni en flexion ni en extension)

Dans cette posture, le repère de référence est défini par la convention suivante :

  * Axe X horizontal et dans le prolongement de l'avant-bras, pointant vers l'avant
  * Axe Y horizontal et pointant vers la gauche
  * Axe Z vertical et pointant vers le haut

Pour le CCC, l'articulation du poignet est modélisée par une séquence de rotations (de 1 à 3 selon le prototype) autour des axes du repère de référence, appliquées dans l'ordre suivant : prono-supination (X), flexion-extension (Z) et déviation radiale-ulnaire (Y). On note θ, φ et ψ les angles articulaires correspondants, respectivement. D'après cette convention, θ est positif en supination, φ est positif en flexion et ψ est positif en déviation ulnaire.

**N.B. :** Les démonstrateurs pour la Fête de la Science font cependant exception à cette convention. En effet, pour des raisons d'agencement des composants, la carte RPi y est installée « en tête à queue » par rapport à l'orientation habituelle sur les autres prototypes. Par conséquent, les axes X et Y du repère de référence de ces prototypes sont à l'opposé de ceux de la convention.

## Comportement du capteur x-IMU

Le référentiel interne de ce capteur est illustré sur la face supérieure de son boîtier. Lors de son allumage, le capteur tare automatiquement son repère d'origine à partir de son orientation à l'instant de l'initialisation. Cependant, pour une raison qui m'échappe, la mesure d'orientation retournée par le capteur n'exprime non pas son orientation instantanée par rapport au repère d'origine, mais l'inverse (le repère d'origine par rapport à son orientation instantanée). Afin de ne pas perturber le fonctionnement des précédents sous-programmes utilisant ce capteur, j'ai préféré ne pas modifier directement le pilote associé au capteur. À la place, j'applique simplement une conjugaison au quaternion que celui-ci retourne avant de le transmettre à la loi de contrôle.

## Configuration du capteur BNO055

Lors de son initialisation (gérée par le pilote correspondant), le capteur est configuré pour fonctionner en mode "IMU", qui permet d'obtenir une mesure d'orientation par fusion des mesures de l'accéléromètre et du gyroscope, tandis que le magnétomètre est désactivé. Le capteur est également réglé pour être cadencé avec une horloge externe, également montée en surface sur le *shield*. Les axes originaux du référentiel interne du capteur sont identifiables à l'aide d'un détrompeur gravé sur le dessus du composant :

![Axes d'origine du référentiel interne du capteur](/doc/img/OriginalReferenceBNO.png)

Suivant le montage standard de la carte RPi sur un prototype (ports USB vers le coude), ces axes originaux se présentent de cette façon :

![Référentiels sur un prototype muni du capteur](/doc/img/ProtoReferenceBNO_FR.png)

Pour transformer ce référentiel interne afin qu'il corresponde au repère de reférence, la configuration du capteur offre deux paramètres. En premier lieu, la disposition des axes se règle à l'aide d'une séquence de trois paires de bits, chacune correspondant à un des axes du référentiel interne. La position de la paire dans la séquence correspond à l'axe original du référentiel interne : Z - Y - X, du poids fort au poids faible. La valeur de la paire correspond à celui qui le remplace : `00` pour X, `01` pour Y, `10` pour Z. La valeur par défaut conserve la disposition originale : `0b100100 = 0x24 = 36`.

En second lieu, les signes des axes se règlent à l'aide d'une séquence de trois bits, chacun correspondant à un des axes du référentiel interne. La position du bit dans la séquence correspond à l'axe du référentiel interne : X - Y - Z, du poids fort au poids faible. La valeur du bit correspond au signe à appliquer à l'axe : 1 pour signe négatif, 0 pour signe positif. La valeur par défaut conserve des signes positifs : `0b000 = 0x00 = 0`. 

Ici, il convient d'appliquer des signes négatifs aux axes Y et Z, sans changer la disposition des axes. Les valeurs correspondantes des paramètres sont `0b011 = 0x03 = 3` pour les signes et `0b100100 = 0x24 = 36` pour la disposition.

**N.B. :** Dans le cas des démonstrateurs Fête de la Science, dont le repère de référence est non-conventionnel, il a été décidé d'adapter le sous-programme correspondant plutôt que de modifier la configuration du capteur inertiel. En effet, étant donné que le mode CCC sur ces prototypes ne concerne qu'un degré de liberté (rotation autour de X), il suffit d'appliquer un changement de signe à la commande motrice pour que le contrôle fonctionne correctement.

## Configuration d'un *Rigid Body*

Dans le cas où la mesure d'orientation est réalisée avec le système Optitrack, l'objet auquel est lié cette mesure est un *rigid body*. Sur le logiciel Motive, un tel objet est défini à l'aide d'au moins trois marqueurs réfléchissants qui demeurent fixes les uns par rapport aux autres tout au long du mouvement. Dans notre cas, on utilise un petit support en plastique auquel sont vissées trois ou quatre sphères réfléchissantes. La fixation au prototype ou au corps d'un participant se fait généralement avec de la bande Velcro.

De la même manière que chaque capteur inertiel embarque un référentiel interne, chaque *rigid body* comporte un référentiel propre, qu'il convient de configurer avant de lancer la boucle de contrôle. Cette configuration prend la forme d'une réinitialisation, action disponible sur Motive à l'aide du menu contextuel (clic droit sur le *rigid body* > "Reset Pivot"). Cette action réoriente le référentiel interne de l'objet de façon à ce qu'à cet instant t, il s'aligne avec le référentiel d'origine de la scène OptiTrack.

![Réinitialisation du référentiel d'un rigid body](/doc/img/ResetReferenceRB.png)

*Avant et après la réinitialisation du référentiel interne*

Lorsque l'orientation d'un *rigid body* est transmise à un prototype *via* l'outil de diffusion de données NatNet (voir [ici](/doc/FR/StreamOptitrack_FR.md)), un autre réglage rentre en jeu, en aval de cette configuration de référentiel interne. En effet, la mesure d'orientation reçue par le prototype dépend aussi du paramètre "Up Axis". Si celui-ci indique "Y Up" (valeur par défaut), les données géométriques diffusées sur le réseau par NatNet seront exprimées suivant les mêmes conventions et référentiels que dans l'interface de Motive. Si le paramètre indique "Z Up", elles seront exprimées dans un référentiel d'origine différent, obtenu par une rotation de -90° autour de X du référentiel d'origine de Motive. Par commodité, je recommande d'utiliser le réglage "Y Up", pour limiter les confusions que peut causer le changement de référentiel.

Dans ces conditions, une fois que le *rigid body* est fixé au prototype, on peut aisément vérifier sur la vue 3D de Motive si le référentiel interne est bien orienté. Ses axes, figurés par des lignes colorées se croisant au point de pivot, devraient apparaître ainsi :

  * X (rouge) vers l'avant du prototype
  * Y (vert) vers la gauche du prototype
  * Z (bleu) vers le haut

![Référentiel interne d'un rigid body](/doc/img/AlignReferenceRB.png)
