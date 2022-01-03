#include "actuator_epos.h"
#include "utils/log/log.h"
#include <cmath>

ActuatorEPOS::ActuatorEPOS(std::string name)
    : EPOS::EPOS()
    , MenuUser("", "", [this]() { on_exit(); })
    , _name(name)
{
}

void ActuatorEPOS::on_exit()
{
}
