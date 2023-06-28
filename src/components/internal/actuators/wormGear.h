#ifndef WORMGEAR_H
#define WORMGEAR_H

#include "actuator.h"
#include <iostream>

namespace Worm {
    static const uint8_t c_address = 0x84;
    static const unsigned int c_incsPerDeg = 14400 / 360;    // Found empirically
    static const unsigned int c_quadPulsesPerSecond = 4867;  // Found with Motion Studio's autotuner
    // Parameters for PID controllers
    static constexpr float c_velKP = 3.5f,
                            c_velKI = 0.6f,
                            c_velKD = 0.f;
    static constexpr float c_posKP = 6.f,
                            c_posKI = 0.f,
                            c_posKD = 0.f;

class WormGearPan : public Actuator {
    public:
        WormGearPan();
        void calibrate();
        void set_velocity_safe(double degPerSec);
        void configLimitSwitches();
        void readInputSettings();
};

class WormGearTilt : public Actuator {
    public:
        WormGearTilt();
        void calibrate();
        void set_velocity_safe(double degPerSec);
};

/* Wiring
  - Red & White: motor power supply (interchangeable)
  - Black: encoder GND
  - Blue: encoder VCC
  - Yellow: encoder signal A
  - Green: encoder signal B
*/

}

#endif // WORMGEAR_H
