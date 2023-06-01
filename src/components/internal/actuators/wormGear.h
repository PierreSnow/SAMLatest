#ifndef WORMGEAR_H
#define WORMGEAR_H

#include "actuator.h"

namespace WormGear {
    static const unsigned int c_incsPerDeg = 50400;
    static const unsigned int c_quadPulsesPerSecond = 584000;
    static constexpr float c_velKP = 0.4,
                           c_velKI = 0.3,
                           c_velKD = 0.2;
    static constexpr float c_posKP = 50.,
                           c_posKI = 0.,
                           c_posKD = 0.;
}

class WormGearPan : public Actuator {
    public:
        WormGearPan();
        void calibrate();
};

class WormGearTilt : public Actuator {
    public:
        WormGearTilt();
        void calibrate();
};

#endif // WORMGEAR_H
