#include "twoDofWrist.h"
#include "utils/log/log.h"

namespace TwoDofWrist {

//
// CONTROLLER SETTINGS
//
PronosupDof::PronosupDof()
    : Actuator("Pronosupination unit in 2-DoF wrist")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M1);

    _menu->set_description("Pronosup 2-DoF wrist - " + read_firmware_version());
    _menu->set_code("pronosup");

    set_params_limits(-180., 180.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

FlexorDof::FlexorDof()
    : Actuator("Flexor unit in 2-DoF wrist")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M2);

    _menu->set_description("Flexor 2-DoF wrist - " + read_firmware_version());
    _menu->set_code("flex");

    set_params_limits(-45., 45.);
    set_params_technical(c_incsPerDeg, 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

//
// CALIBRATION SETTINGS
//
void PronosupDof::calibrate()
{
    Actuator::calibrate(18., 120., 1., false);
    move_to(0., 20., true);
}

void FlexorDof::calibrate()
{
    Actuator::calibrate(18., 23., 1., false);
    move_to(0., 20., true);
}

//
// MOTION
//

}
