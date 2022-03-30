#ifndef DEMOIMU2DOF_H
#define DEMOIMU2DOF_H

#include "control/algo/lawimu_wrist.h"
#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <components/internal/gpio/gpio.h>

class DemoIMU2dof : public ThreadedLoop {
public:
    explicit DemoIMU2dof(std::shared_ptr<SAM::Components> robot);
    ~DemoIMU2dof() override;

private:
    void tare_IMU();
    void action_loop_imu();
    void action_loop_pb();

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> _robot;

    clock::time_point _start_time;

    LawIMU_wrist _lawimu;
    double _lambdaW;
    double _thresholdW;
    int _cnt;
    bool _start; // indicates weither the loop is working
};

#endif // DEMO_IMU_2DOF_H
