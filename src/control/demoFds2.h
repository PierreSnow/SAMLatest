#ifndef DEMOFDS2_H
#define DEMOFDS2_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "utils/threaded_loop.h"
#include <array>


class DemoFDS2 : public ThreadedLoop {
public:
    explicit DemoFDS2(std::shared_ptr<SAM::Components> robot);
    ~DemoFDS2() override;

private:
    // Toggling active joint is done by pressing both buttons (copress) for 15 consecutive timesteps
    static const int c_nPrevCopress = 20;  // How many previous timesteps to consider for copress detection
    static inline const struct LedStrip::color c_colorModeA = LedStrip::green,
                                               c_colorModeB = LedStrip::blue;
    static const TaskaHand::GRIP c_gripModeA = TaskaHand::GRIP::GRIP_CLOSEPINCER,
                                 c_gripModeB = TaskaHand::GRIP::GRIP_CUSTOM2;

    void driveJoint(int rightValue, int leftValue);

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    int cnt_;

    std::array<std::function<void(void)>, 3> handActions_;  // Hand: open, close, stop
    // Intensity for hand closing speed
    uint16_t handSpeed_ = 4;
    // Current mode (A or B)
    bool b_isModeA_;
};

#endif // DEMOFDS2_H
