#include "wormGear.h"

using namespace WormGear;

WormGearTilt::WormGearTilt()
    : Actuator("Worm Gear Motor")
{
    init("/dev/ttyAMA0", B230400, 0x84, RoboClaw::M2);

    _menu->set_description("Worm gear motor actuating tilt motion - " + read_firmware_version());
    _menu->set_code("wormtilt");

    set_params_limits(-120., 120.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

void WormGearTilt::calibrate()
{
    Actuator::calibrate(15, 2, 0.5, false);
    move_to(0, 30, true);
}
