#ifndef LKTECHBRAKE_H
#define LKTECHBRAKE_H

#include "LKTechActuator.h"

class LKTechWithBrake : public LKTechActuator {
public:
    LKTechWithBrake(std::string socketName, uint8_t motorId,
                    bool brakeInitStatus);  // Whether brake should be active when initializing

    void setBrake(bool on);
    bool readBrakeStatus();
    bool getBrakeStatus() { return b_isBrakeOn_; }

    void setVelocity(double vel);  // [°/s]
    void setCurrent(double curr);  // [mA] ?
    void setGoal(double goal, double vel);

private:
    bool b_isBrakeOn_ = false;
};

#endif // LKTECHBRAKE_H
