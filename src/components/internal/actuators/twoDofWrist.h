#ifndef TWODOFWRIST_H
#define TWODOFWRIST_H

#include "actuator.h"
#include <iostream>

namespace TwoDofWrist {
    static const uint8_t c_address = 0x85;
    static const unsigned int c_incsPerDeg = 1;    // Found empirically
    static const unsigned int c_quadPulsesPerSecond = 1;  // Found with Motion Studio's autotuner
    // Parameters for PID controllers
    static constexpr float c_velKP = 3.5f,
                            c_velKI = 0.6f,
                            c_velKD = 0.f;
    static constexpr float c_posKP = 6.f,
                            c_posKI = 0.f,
                            c_posKD = 0.f;

class PronosupDof : public Actuator {
    public:
        PronosupDof();
        void calibrate();
};

class FlexorDof : public Actuator {
    public:
        FlexorDof();
        void calibrate();
};

}

#endif // WORMGEAR_H
