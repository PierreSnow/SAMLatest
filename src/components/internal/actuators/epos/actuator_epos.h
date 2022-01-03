#ifndef ACTUATOR_EPOSH
#define ACTUATOR_EPOSH

#include "epos.h"
#include "utils/interfaces/menu_user.h"
#include <string>

class ActuatorEPOS : public EPOS, public MenuUser {
public:
    ActuatorEPOS(std::string name);
    virtual ~ActuatorEPOS() {}

protected:
    virtual void on_exit();

private:
    std::string _name;
};

#endif // ACTUATOR_H
