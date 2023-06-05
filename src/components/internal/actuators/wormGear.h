#ifndef WORMGEAR_H
#define WORMGEAR_H

#include "actuator.h"
#include <iostream>

namespace Worm {
    // @SM Check parameters
    static const uint8_t c_address = 0x84;
    static const unsigned int c_incsPerDeg = 14400 / 360;  // Found empirically
    // QPPS = 4 pulses * 360 degrees / 60 seconds * 6000 rpm * N increments per degree
    static const unsigned int c_quadPulsesPerSecond = 4 * 360 / 60 * 6000 * c_incsPerDeg;
    // Parameters for PID controllers
    static constexpr float c_velKP = 4.f,
                            c_velKI = 0.8f,
                            c_velKD = 0.f;
    static constexpr float c_posKP = 8.f,
                            c_posKI = 0.f,
                            c_posKD = 0.f;

class WormGearPan : public Actuator {
    public:
        WormGearPan();
        void configLimitSwitches();
        void calibrate();
        void set_velocity_safe(double degPerSec);
};

class WormGearTilt : public Actuator {
    public:
        WormGearTilt();
        void calibrate();
        void set_velocity_safe(double degPerSec);
};
}

#endif // WORMGEAR_H
