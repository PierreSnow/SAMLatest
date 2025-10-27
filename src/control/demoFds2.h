#ifndef DEMOFDS2_H
#define DEMOFDS2_H

#include "sam/sam.h"
#include "components/internal/gpio/gpio.h"
#include "utils/threaded_loop.h"
#include <array>


class DemoFDS2 : public ThreadedLoop {
public:
    explicit DemoFDS2(std::shared_ptr<SAM::Components> robot);
    ~DemoFDS2() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    std::array<std::function<void(void)>, 3> handActions_;  // Hand: open, close, stop
    // Intensity for hand closing speed
    uint16_t handSpeed_ = 6;
};

#endif // DEMOFDS2_H
