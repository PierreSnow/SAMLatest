#include "actuator_epos.h"
#include "utils/log/log.h"
#include <cmath>
#include <iostream>

ActuatorEPOS::ActuatorEPOS(std::string name)
    : EPOS::EPOS()
    , MenuUser("", "", [this]() { on_exit(); })
    , _name(name)
{
    std::cout << _name << " created" << std::endl;
    _menu->add_item("s", "Stop", [this](std::string) {
        SetQuickStopState();
    });
    _menu->add_item("ppm", "Profile Position Mode", [this](std::string args) {
        ActivateProfilePositionMode(); SetEnableState();
    });
    _menu->add_item("g", "Go to", [this](std::string args) {if (args.length() > 0) {
        MoveToPosition(std::stoi(args));
    }});
    _menu->add_item("pvm", "Profile Velocity Mode", [this](std::string args) {
        ActivateProfileVelocityMode(); SetEnableState();
    });
    _menu->add_item("v", "Set velocity", [this](std::string args) {if (args.length() > 0) {
        MoveWithVelocity(std::stoi(args));
    }});
    _menu->add_item("e", "Get encoder", [this](std::string args) {
        int32_t pos;
        GetPositionIs(pos);
        std::cout << "Position: " << pos << std::endl;
    });
    _menu->add_item("c", "Clear fault",[this](std::string args) {
        ClearFault();
    });
}

void ActuatorEPOS::on_exit()
{
}
