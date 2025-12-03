#ifndef DEMOFDS2_H
#define DEMOFDS2_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include <vector>


class DemoFDS2 : public ThreadedLoop {
public:
    explicit DemoFDS2(std::shared_ptr<SAM::Components> robot);
    ~DemoFDS2() override;

private:
    static constexpr double c_period = 40;  // [ms]
    static inline const std::vector<std::string>
        c_gripSeq = { "oppos",
                      "thumb",
                      "sweep" };

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void changeGripPattern(std::string gripCode);

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    // Intensity for hand closing speed
    uint16_t handSpeed_ = 6;
    SAM::Joints::State handState_;
    int gripSeqIndex_ = 0;
};

#endif // DEMOFDS2_H
