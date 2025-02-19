#ifndef DEMOEMGPOT_H
#define DEMOEMGPOT_H

#include "sam/sam.h"
#include "components/internal/gpio/gpio.h"
#include "utils/threaded_loop.h"
#include <array>

class DemoEmgPot : public ThreadedLoop {
public:
    explicit DemoEmgPot(std::shared_ptr<SAM::Components> robot);
    ~DemoEmgPot() override;

private:
    enum ActuatorState {
        STOP,
        SUPIN_OR_OPEN,
        PRONAT_OR_CLOSE
    };

    // Toggling active joint is done by contracting both
    // muscles (co-contration) for 20 consecutive timesteps
    static const int c_nPrevCocontract = 20;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void readAdc(uint16_t* values);

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    // Analog inputs
    uint16_t adcValues_[2 + 2];
    // Which joint to put in motion
    int activeJoint_;  // 0: wrist, 1: hand
    ActuatorState activeJointState_ = STOP;
    // Possible actions for each actuator
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;
    // Intensity for hand closing speed
    uint16_t handSpeed_ = 4;
};

#endif // DEMOEMGPOT_H
