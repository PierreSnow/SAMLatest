# Ajouter un sous-programme de contrôle à SAM

Que ce soit pour ajouter un démonstrateur, une expérimentation ou un prototype, l'expansion des fonctionnalités de SAM peut se faire par la création d'un sous-programme supplémentaire implémentant une nouvelle stratégie de contrôle.

## Fichiers à créer

Ils sont au nombre de deux : un fichier source `NewControl.cpp` et un fichier en-tête `NewControl.h`, à placer ensemble dans le dossier `src/control`. Cette paire de fichiers doit définir une nouvelle classe `NewControl` héritant de `ThreadedLoop` et implémentant des surcharges de `setup()`, `cleanup()` et `loop()`. Usuellement, la classe comporte aussi un attribut `robot_` rassemblant les composants du prototype sur lequel le programme SAM est déployé, et passé en argument du constructeur sour la forme d'un objet de type `std::shared_ptr<SAM::Components>`.

Le squelette minimal de l'en-tête est le suivant :

```cpp
#include "sam/sam.h"
#include "utils/threaded_loop.h"

class NewControl : public ThreadedLoop {
public:
    explicit NewControl(std::shared_ptr<SAM::Components> robot);
    ~NewControl() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;
};
```

Le squelette minimal du fichier source est le suivant :

```cpp
#include "NewControl.h"
#include "utils/check_ptr.h"

NewControl::NewControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("New Control", 0.01)
    , robot_(robot)
{
    if (!check_ptr(robot_)) {
        throw std::runtime_error("New Control is missing components");
    }

    _menu->set_code("newcontrol");
    _menu->set_description("New control");
}

NewControl::~NewControl()
{
    stop_and_join();
}

bool NewControl::setup()
{
    return true;
}

void NewControl::cleanup()
{
}

void NewControl::loop(double dt, clock::time_point time)
{
}
```

Dans le constructeur, la vérification de la disponibilité des composants requis se fait en appelant la fonction `check_ptr()`. Cette fonction admet un nombre arbitraire de pointeurs en arguments et retourne « vrai » si et seulement si tous les pointeurs référencent des objets existants. Cependant, un appel à `check_ptr()` n'est valide que si tous les arguments sont des pointeurs de même variété : soit `unique_ptr`, soit `shared_ptr`, mais pas un mélange des deux. En particulier, les variables `robot_->joints.wrist_pronation` et `robot_->joints.wrist_flexion` sont des `shared_ptr`, tandis que les autres composants du prototype sont déclarés comme des `unique_ptr`. Ainsi, il peut être nécessaire de procéder à deux appels distincts à `check_ptr()`, un pour chaque variété de pointeur.

Il a également été observé que la présence de certains caractères non alpha-numériques dans le nom de la `ThreadedLoop` (l'argument `"New Control"` dans l'exemple) pouvaient déclencher une erreur de segmentation lors de la phase d'initialisation du programme. L'origine exacte de l'occurrence de cette erreur est encore inconnue, alors il reste recommandé de s'en tenir à des lettres, chiffres et espaces pour cette chaîne de caractères

## Fichiers à modifier

Pour que ces nouveaux fichiers soient compilés avec le reste de SAM, il faut ajouter le fichier source à la (longue) liste des cibles `sam_src` dans le fichier `meson.build`. Pour cela, il suffit d'ajouter, entre guillemets simples, le chemin du fichier source depuis la racine du projet SAM : `'src/control/NewControl.cpp'`.
Cependant, même si ce fichier est compilé, le nouveau sous-programme n'apparaît pas de lui-même dans le menu principal de SAM. En effet, à ce stade, aucune instance de la classe `NewControl` n'est créée. Pour cela, il reste deux fichiers à modifier : ceux définissant la classe `SAManager` qui structure l'exécution du programme SAM. Ces fichiers sont situés dans le dossier `src/sam`.

Dans `samanager.h`, deux lignes sont à ajouter. La première, à placer dans le préambule, ajoute une dépendance :

```cpp
#include "control/NewControl.h"
```

La seconde, à placer parmi les membres de classe privés, ajoute un attribut correspondant au nouveau sous-programme :

```cpp
std::unique_ptr<NewControl> _newControl;
```

Dans `samanager.cpp`, une ligne et un bloc d'instructions sont à ajouter. La première, à placer dans la fonction `SAManager::fill_menus()`, ajoute une entrée qui rendra accessible le sous-programme depuis le menu principal de SAM :

```cpp
_main_menu->add_submenu_from_user(_newControl);
```

Le second, à placer dans la fonction `SAManager::instantiate_controllers()`, tente de créer un objet `NewControl` et évite que le programme ne plante en cas d'erreur :

```cpp
try {
    _newControl = std::make_unique<NewControl>(_robot);
} catch (std::exception&) {
}
```

Lors de sa phase d'initialisation, le programme SAM utilise ce procédé pour essayer de « charger » tous les sous-programmes, éliminer un par un ceux qui provoquent une erreur lors de leur chargement, et ne conserver ainsi que ceux pour lesquels tous les composants nécessaires sont disponibles.
