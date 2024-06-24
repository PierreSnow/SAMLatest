#include "wormGear.h"
#include "utils/log/log.h"

namespace Worm {

//
// CONTROLLER SETTINGS
//
WormGearPan::WormGearPan()
    : Actuator("Worm Gear Pan")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M1);

    _menu->set_description("Worm gear pan motor - " + read_firmware_version());
    _menu->set_code("wormpan");
    _menu->add_item("ris", "Read input settings", [this](std::string arg) { readInputSettings(); });

    set_params_limits(-55., 55.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);

    configLimitSwitches();
}

WormGearTilt::WormGearTilt()
    : Actuator("Worm Gear Tilt")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M2);

    _menu->set_description("Worm gear tilt motor - " + read_firmware_version());
    _menu->set_code("wormtilt");

    set_params_limits(-30., 20.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

//
// CALIBRATION SETTINGS
//
void WormGearPan::calibrate()
{
    Actuator::calibrate(-35., -57.5, 1., false);
    move_to(0., 20., true);
}

void WormGearTilt::calibrate()
{
    Actuator::calibrate(30., 23., 1., false);
    move_to(0., 20., true);
}


//
// MISC
//
void WormGearPan::set_velocity_safe(double degPerSec)  // @SM move even if not calibrated
{
    set_velocity(degPerSec);
}

//
// UTILITY FUNCTIONS
// N.B. Even though these functions are members of the WormGearPan
// class, their features are related to BOTH MOTORS (pan & tilt)
//
void WormGearPan::configLimitSwitches()
{
    // 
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

void WormGearPan::readInputSettings()
{
    uint8_t inputSettings[3];
    getControlInputs(inputSettings);
    printf("%u\t%u\t%u\n", inputSettings[0], inputSettings[1], inputSettings[2]);
}

}
