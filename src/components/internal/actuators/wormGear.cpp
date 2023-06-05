#include "wormGear.h"

namespace Worm {

// Motor actuating pan DoF
Worm::WormGearPan::WormGearPan()
    : Actuator("Worm Gear Pan")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M1);

    _menu->set_description("Worm gear pan motor - " + read_firmware_version());
    _menu->set_code("wormpan");

    set_params_limits(-120., 120.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);

    configLimitSwitches();
}

void Worm::WormGearPan::configLimitSwitches()
{
    // Configure limit switches on both ends of both motors' ranges of motion
    setControlInputs(0x00, 0x32, 0x32);
    // Even though this class is associated with the motor on channel M1,
    // this method affects BOTH MOTORS in terms of behavior!
}

void Worm::WormGearPan::set_velocity_safe(double degPerSec)
{
    set_velocity(degPerSec);
}

void Worm::WormGearPan::calibrate()
{
    set_encoder_position(0);
    set_calibrated(true);
}


// Motor actuating tilt DoF
Worm::WormGearTilt::WormGearTilt()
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

void Worm::WormGearTilt::set_velocity_safe(double degPerSec)
{
    set_velocity(degPerSec);
}

void Worm::WormGearTilt::calibrate()
{
    set_encoder_position(0);
    set_calibrated(true);
}
}
