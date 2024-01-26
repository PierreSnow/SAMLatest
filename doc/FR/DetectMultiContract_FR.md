# Détection des contractions multiples

## Principe général

Pour le pilotage du prototype Cybathlon, le sous-programme correspondant est capable de détecter des contractions doubles et triples du biceps (EMG1) ou du triceps (EMG2) afin de déclencher des mouvements de la main. Cette détection repose sur une machine à états, dont les transitions dépendent des niveaux de contractions musculaires tels que mesurés par les électrodes. Trois cas de figure sont considérés pour produire une transition :

  * Biceps contracté seul
  * Triceps contracté seul
  * Biceps et triceps relâchés simultanément

Cependant, aucune transition n'est produite si le biceps et le triceps sont tous les deux contractés. De plus, la machine ne prend pas en charge la détection d'une alternance de contractions biceps-triceps.

## Graphe de transition

![Graphe de transition de la machine à états](/doc/img/ContractStateMachine_FR.png)

*Depuis chaque état, une transition vers 0 est possible mais par souci de lisibilité, les flèches correspondantes ne sont pas toutes représentées ici.*

Du fait d'un fonctionnement identique de la machine pour chacun des deux muscles, ce graphe présente une structure symétrique. De chaque côté, la machine part de l'état neutre (0), compte les alternances d'états « contractés » et d'états « relâchés » puis déclenche une action avant de revenir à l'état neutre :

| Étape                 | Biceps | Triceps |
|-----------------------|--------|---------|
| Première contraction  | 11     | 21      |
| Premier relâchement   | 01     | 04      |
| Deuxième contraction  | 12     | 22      |
| Deuxième relâchement  | 02     | 05      |
| Troisième contraction | 13     | 23      |
| Troisième relâchement | 03     | 06      |
| Contraction maintenue | 19     | 29      |

Si une période de contraction ou de relâchement est trop courte, la machine revient à un état neutre, ce qui équivaut à la réinitialisation du compteur d'alternances contracté/relâché. Si une période de contraction est maintenue plutôt que d'être suivie d'un relâchement, ce maintien déclenche la fermeture (biceps) ou l'ouverture (triceps) de la main. Les changements de posture sont déclenchés par un deuxième ou troisième relâchement ayant duré assez longtemps. La façon dont la nouvelle posture de main est déterminée dépend alors du muscle et du nombre de contractions successives :

  * La double contraction de biceps alterne entre postures 1 et 2
  * La double contraction de triceps alterne entre postures 3 et 4
