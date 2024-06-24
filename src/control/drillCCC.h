#ifndef DRILLCCC_H
#define DRILLCCC_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"

class DrillCCC : public ThreadedLoop {
public:
    explicit DrillCCC(std::shared_ptr<SAM::Components> robot);
    ~DrillCCC() override;

private:
    // Conversion factors to get angular positions in rad from encoder outputs
    static constexpr double c_encoderPanGain = Worm::c_incsPerDeg * 180. / M_PI;

    void getQuatFromImu();
    void tareImu();

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    int cnt_;  // Timestep counter

    // IMU control
    Eigen::Quaterniond quatRecord_;
    LawImu2Dof lawImu_;
    // Parameter for low-pass update of reference posture
    double lowPassAlpha_ = 0.007;
};

#endif // DRILLCCC_H
