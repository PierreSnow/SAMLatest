#ifndef TWODOFACTUATORS_H
#define TWODOFACTUATORS_H

#include "components/internal/actuators/actuator.h"

namespace TwoDofWrist {
    static const uint8_t c_address = 0x85;
    // Common parameters for PID controllers
    static constexpr float c_velKP = 3.5f,
                            c_velKI = 0.6f,
                            c_velKD = 0.f;
    static constexpr float c_posKP = 6.f,
                            c_posKI = 0.f,
                            c_posKD = 0.f;

class Pronosup : public Actuator {
public:
    static const unsigned int c_gearRatio = 370 * 8,
                              c_incsPerDeg = c_gearRatio * 1,
                              c_quadPulsesPerSecond = 1;  // @SM Find

    Pronosup();
    void calibrate();
    void set_velocity_safe(double deg_s);
};

class Flexor : public Actuator {
public:
    static const unsigned int c_gearRatio = 1621,
                              c_incsPerDeg = c_gearRatio * 1,
                              c_quadPulsesPerSecond = 1;  // @SM Find
    static constexpr double c_maxAbsAngle = 50.;

    Flexor();
    void calibrate();
    void calibSafe();  // Accessible by coupled controller but not command-line features
    void set_velocity_safe(double deg_s);
};

}

#endif // TWODOFACTUATORS_H
