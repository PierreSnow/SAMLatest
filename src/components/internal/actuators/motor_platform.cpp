#include "motor_platform.h"
#include <iostream>
MotorPlatform::MotorPlatform()
    : ActuatorEPOS("motor_platform")
{

    init("can1", 2);
    _menu->set_description("Motor Platform");
	_menu->set_code("motor_p");
}