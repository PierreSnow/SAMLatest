#include "wormGear.h"

namespace Worm {
//______________________//
//  //  // PAN  //  //  //

Worm::WormGearPan::WormGearPan()
    : Actuator("Worm Gear Pan")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M1);

    _menu->set_description("Worm gear pan motor - " + read_firmware_version());
    _menu->set_code("wormpan");
    _menu->add_item("ris", "Read input settings", [this](std::string arg) { readInputSettings(); });

    set_params_limits(-135., 135.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);

    configLimitSwitches();
}

void Worm::WormGearPan::set_velocity_safe(double degPerSec)
{
    set_velocity(degPerSec);
}

void Worm::WormGearPan::calibrate()
{
    Actuator::calibrate(-25., -135., 2., false);
    move_to(0., 25., true);
}

void Worm::WormGearPan::configLimitSwitches()
{
    // N.B. Even though the WormGearPan class is linked to channel M1,
    // this configuration step affects BOTH MOTORS in terms of behavior!
    uint8_t inputSettings[3];
    getControlInputs(inputSettings);
    // Configure limit switches on both ends of both motors' ranges of
    // motion (S4 and S5) but preserve previous setting for S3
    if (inputSettings[1] != 0x02 && inputSettings[2] != 0x02) {
        setControlInputs(inputSettings[0], 0x02, 0x02);
        // According to RC user manual, 0x32 sets inputs as limits on both ends
        // However, configuring this behavior with Motion Studio writes 0x02 instead
        // Maybe this discrepancy is related to a change of firmware?
    }
}

void Worm::WormGearPan::readInputSettings()
{
    uint8_t inputSettings[3];
    getControlInputs(inputSettings);
    printf("%u\t%u\t%u\n", inputSettings[0], inputSettings[1], inputSettings[2]);
}


//______________________//
//  //  // TILT //  //  //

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
    Actuator::calibrate(-25., -135., 2., false);
    move_to(0., 25., true);
}

}
