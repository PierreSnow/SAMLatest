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
    Actuator::calibrate(-25., -55., 1., false);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    forward(25);
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    move_to(0., 20., true);
}

void WormGearTilt::calibrate()
{
    Actuator::calibrate(22., 23., 1., false);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    backward(25);
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    move_to(0., 20., true);
}

//
// UTILITY FUNCTIONS
// N.B. Even though these functions are members of the WormGearPan
// class, their features are related to BOTH MOTORS (pan & tilt)
//
void WormGearPan::configLimitSwitches()
{
    uint8_t inputSettings[3];
    getControlInputs(inputSettings);
    // Configure limit switches connected to input pins S4 and S5
    // S4: stop pan motor if it is moving backward (0x22)
    // S5: stop tilt motor if it is moving forward (0x12)
    // Previous setting for S3 is preserved
    if (inputSettings[1] != 0x22 && inputSettings[2] != 0x12) {
        setControlInputs(inputSettings[0], 0x22, 0x12);
    }
}

void WormGearPan::readInputSettings()
{
    uint8_t inputSettings[3];
    getControlInputs(inputSettings);
    printf("0x%X\t0x%X\t0x%X\n", inputSettings[0], inputSettings[1], inputSettings[2]);
}

}
