#ifndef TWODOFACTUATORS_H
#define TWODOFACTUATORS_H

#include "components/internal/actuators/actuator.h"
#include <cmath>

namespace TwoDofWrist {
    static const uint8_t c_address = 0x85;
    // Common parameters for PID controllers
    static constexpr float c_posKP = 6.f,
                            c_posKI = 0.f,
                            c_posKD = 0.f;

class Pronosup : public Actuator {
public:
    static constexpr double c_maxAbsAngle = 1800.,
                            c_gearRatio = 5175. / 247. * 8.,
                            c_incsPerDeg = c_gearRatio * 4096. / 360.;
    static const unsigned int c_quadPulsesPerSecond = 492750;
    static constexpr float c_velKP = 0.085f,
                            c_velKI = 0.006f,
                            c_velKD = 0.f;

    Pronosup();
    void calibrate();
    void set_velocity_safe(double deg_s);
    void stopHere();
};

class Flexor : public Actuator {
public:
    static constexpr double c_maxAbsAngle = 48.,
                            c_gearRatio = 300564. / 1300. * 31. / 35.,
                            c_incsPerDeg = c_gearRatio * 4096. / 360.;
    static const unsigned int c_quadPulsesPerSecond = 448687;
    static constexpr float c_velKP = 0.15f,
                            c_velKI = 0.01f,
                            c_velKD = 0.f;

    Flexor();
    void calibrate();
    void set_velocity_safe(double deg_s);
    void stopHere();
};

}

#endif // TWODOFACTUATORS_H
