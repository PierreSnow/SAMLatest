#include "wristActuators.h"
#include "utils/log/log.h"
#include <iostream>

namespace TwoDofWrist {

Pronosup::Pronosup()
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

Flexor::Flexor()
    : Actuator("Flexor unit in 2-DoF wrist")
{
    init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M2);

    _menu->set_description("Flexor 2-DoF wrist - " + read_firmware_version());
    _menu->set_code("flex");

    set_params_limits(-180, 180);  // Intrinsic angular limits are ignored by coupled control
    // Actual encoder ratio is non-integer but Actuator class stores
    // it as unsigned int, so value is rounded to nearest integer
    set_params_technical(static_cast<unsigned int>(c_incsPerDeg + 0.5), 100);
    set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

//
// "Shallow" methods ensure that command-line features do not result in unsafe behavior by ignoring actuator coupling
//
void Flexor::calibSafe()
{
    Actuator::calibrate(10., 50., 1., false);
    move_to(0., 25., true);
}

void Pronosup::calibrate()
{
    set_calibrated(false);
    std::cout << "Calibration unavailable. Use coupled 2-DoF wrist control instead" << std::endl;
}

void Flexor::calibrate()
{
    set_calibrated(false);
    std::cout << "Calibration unavailable. Use coupled 2-DoF wrist control instead" << std::endl;
}

void Pronosup::set_velocity_safe(double deg_s)
{
    std::cout << "Velocity control unavailable. Use coupled 2-DoF wrist control instead" << std::endl;
}

void Flexor::set_velocity_safe(double deg_s)
{
    std::cout << "Velocity control unavailable. Use coupled 2-DoF wrist control instead" << std::endl;
}

}
