#include "custom_elbow.h"

CustomElbow::CustomElbow()
    : Actuator("Custom Elbow")
{
    init("/dev/ttyAMA0", B230400, 0x82, RoboClaw::M1);

    _menu->set_description("Custom Elbow - " + read_firmware_version());
    _menu->set_code("elbow");

    set_params_limits(-115.0, 0.0);
    set_params_technical(4065, 100);
    set_params_velocity(0.199f, 0.014f, 0, 268700);
    set_params_position(19.3f, 0., 0., 0., 0., -115., 0.);
}

void CustomElbow::calibrate()
{
    Actuator::calibrate(35, 0.1, 2, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    move_to(-20, 40, false);
}
