#ifndef OPTICCC_H
#define OPTICCC_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"

class OptiCCC : public ThreadedLoop {
public:
    explicit OptiCCC(std::shared_ptr<SAM::Components> robot);
    ~OptiCCC() override;

private:
    // Conversion factors to get angular positions in rad from encoder outputs
    static constexpr double c_encoderPronoSupGain = 1000. * 180. / M_PI, c_encoderFlexExtGain = 8500. * 180. / M_PI;
    // Colors for indicating current mode with LED strip
    static inline const struct LedStrip::color
        c_1DoFColor = LedStrip::blue,
        c_2DoFColor = LedStrip::green;

    void getQuatFromOpti();
    void tareOpti();
    void toggleSecondDoF();

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    int cnt_;  // Timestep counter

    // CCC
    Eigen::Quaterniond quatRecord_;
    bool b_is2DoFMode_;  // Which CCC mode is running
    LawImu2Dof lawImu_;
};

#endif // OPTICCC_H
