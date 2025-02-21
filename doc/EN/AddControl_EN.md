# Add a control sub-program

Whether it be for an experiment, a prototype or a demonstration, expanding SAM's features can be done by creating an additional control sub-program implementing a new control scheme.

## Files to create

There are two of them: a source file `NewControl.cpp` and a header file `NewControl.h`, to place in the folder `src/control`. This pair of file must define a new class `NewControl` heritating from `ThreadedLoop` and overriding the methods `setup()`, `cleanup()` and `loop()`. Usually, the class also includes an attribute `robot_` gathering all the components of the prototype on which SAM is deployed, and passed as argument to the constructor in the form of an object of type `std::shared_ptr<SAM::Components>`.

The header file's minimal outline is:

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

The source file's minimal outline is:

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

In the constructor, the availability of required components is done with calls to the function `check_ptr()`. This function takes an arbitrary number of pointers as arguments and returns "true" if and only if all the pointers reference existing objects. However, a call to `check_ptr()` is valid only if all arguments are pointers of the same variety: either `unique_ptr` or `shared_ptr` but not a mix of both. In particular, the variables `robot_->joints.wrist_pronation` and `robot_->joints.wrist_flexion` are `shared_ptr`, whereas the rest of the prototype's components are declared as `unique_ptr`. As a result, it may be necessary to perform two different calls to `check_ptr()`, one for each pointer variety.

It has also been observed that the presence of certain non alpha-numerical characters in the `ThreadedLoop`'s name (the argument `"New Control"` in this example) may trigger a segmentation fault during the program's initialisation phase. The exact origin of this error remains unknown, so it is recommended to only use digits, letters and spaces in this string.

## Files to edit

In order for these new files to be compiled with the rest of SAM, the source file needs to be added to the (long) list of targets `sam_src` in the file `meson.build`. To achieve this, just add, between simple quotes, the source file's path from the root of the project SAM: `'src/control/NewControl.cpp'`. However, even if this file is compiled, the new sub-program will not appear right away in SAM's main menu. Indeed, at this stage, no instance of the class `NewControl` is being created. For this to be the case, there are two files left to edit: those defining the class `SAManager` which underlies the execution of the program. These files are located in the folder `src/sam`.

In `samanager.h`, two lines must be added. The first, in the preamble, adds a dependency:

```cpp
#include "control/NewControl.h"
```

The second, among the private class members, add an attribute corresponding to the new sub-program:u sous-programme :

```cpp
std::unique_ptr<NewControl> _newControl;
```

In `samanager.cpp`, a line and a block of instructions must be added. The former, in the method `SAManager::fill_menus()`, adds an entry which will make the sub-program accessible from SAM's main menu:

```cpp
_main_menu->add_submenu_from_user(_newControl);
```

The latter, in the method `SAManager::instantiate_controllers()`, attempts to create an object `NewControl` and avoids a fatal crash in case of an error being raised:

```cpp
try {
    _newControl = std::make_unique<NewControl>(_robot);
} catch (std::exception&) {
}
```

During its initialization phase, the SAM program uses this process to try "loading" all the sub-programs, filter out one by one those that generate an error when loading, and only keep those where all the required components are available.
