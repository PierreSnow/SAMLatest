#include "wormGear.h"

using namespace WormGear;

WormGearPan::WormGearPan()
    : Actuator("Worm Gear Pan")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M1);

    _menu->set_description("Worm gear pan motor - " + read_firmware_version());
    _menu->set_code("wormpan");

    set_params_limits(-120., 120.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

void WormGearPan::set_velocity_safe(double degPerSec)
{
    set_velocity(degPerSec);
}

void WormGearPan::calibrate()
{
    set_encoder_position(0);
    set_calibrated(true);
}
