#ifndef LKTECHBRAKE_H
#define LKTECHBRAKE_H

#include "LKTechActuator.h"

class LKTechWithBrake : public LKTechActuator {
public:
    LKTechWithBrake(std::string name, std::string socketName, uint8_t motorId,
                    bool brakeInitStatus);  // Whether brake should be active when initializing

    //void loop(double dt, clock::time_point time) override;

    void setBrake(bool on);
    bool readBrakeStatus();
    bool getBrakeStatus() { return b_isBrakeOn_; }

private:
    bool b_isBrakeOn_ = false;

};

#endif // LKTECHBRAKE_H
