#include "wormGear.h"

using namespace WormGear;

WormGearTilt::WormGearTilt()
    : Actuator("Worm Gear Tilt")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M2);

    _menu->set_description("Worm gear tilt motor - " + read_firmware_version());
    _menu->set_code("wormtilt");

    set_params_limits(-120., 120.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

void WormGearTilt::set_velocity_safe(double degPerSec)
{
    set_velocity(degPerSec);
}

void WormGearTilt::calibrate()
{
    set_encoder_position(0);
    set_calibrated(true);
}
