#ifndef DEMOFDS2_H
#define DEMOFDS2_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include <array>


class DemoFDS2 : public ThreadedLoop {
public:
    explicit DemoFDS2(std::shared_ptr<SAM::Components> robot);
    ~DemoFDS2() override;

private:
    // Toggling active joint is done by pressing both buttons (copress)
    static const int c_nPrevCopress = 6;  // How many previous timesteps to consider for copress detection
    static constexpr double c_period = 40;  // [ms]
    // Colors for indicating active joint with LED strip
    static inline const std::array<LedStrip::color, 2>
        c_activeJointColors = { LedStrip::blue,
                                LedStrip::green };

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3> jointActions);

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    // Which joint to put in motion
    int activeJoint_;  // 0: wrist, 1: hand
    // Possible actions for each actuator
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;
    // Intensity for hand closing speed
    uint16_t handSpeed_ = 8;
};

#endif // DEMOFDS2_H
