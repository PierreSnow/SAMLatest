#ifndef DRILLSTAB_H
#define DRILLSTAB_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"

class DrillStab : public ThreadedLoop {
public:
    explicit DrillStab(std::shared_ptr<SAM::Components> robot);
    ~DrillStab() override;

private:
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
    double kP_ = 2.;         // Proportional gain for stabilization
    double angThresh_ = 3.;  // Dead zone threshold [°]
};

#endif // DRILLSTAB_H
