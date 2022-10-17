#ifndef DEMOFDS_H
#define DEMOFDS_H

#include "control/algo/lawimu_wrist.h"
#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <components/internal/gpio/gpio.h>

class DemoFDS : public ThreadedLoop {
public:
    explicit DemoFDS(std::shared_ptr<SAM::Components> robot);
    ~DemoFDS() override;

private:
    // Toggling active joint is done by pressing both buttons (copress) for 10 consecutive timesteps
    static const int c_nPrevCopress = 20;  // How many previous timesteps to consider for copress detection
    static const bool c_useElbow = false;  // Should the prototype use the elbow joint

    void tareImu();
    void displayPin();
    void resetBeforeToggle();
    void actionLoopImu();
    void actionLoopPb();
    void driveJoint(bool rightPbEdge, bool leftPbEdge, bool justReleased, std::vector<std::function<void(void)>>);

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    // IMU control
    bool b_isImuMode_;  // Whether IMU mode is running (false means push-button mode)
    int cnt_;           // Initialization counter for reference frame calibration
    LawIMU_wrist lawImu_;
    double lambdaW_;
    double thresholdW_;

    // Which joint to put in motion
    bool b_isWristActive_;
    std::vector<std::function<void(void)>> wristActions_;  // Possible actions for wrist: turn right, turn left, stop
    std::vector<std::function<void(void)>> handActions_;  // Possible actions for elbow: open, close, stop

    // Input pins to read buttons state
    GPIO pinRight_;  // Pin connected to right push-button (LOW means button is pushed)
    GPIO pinLeft_;   // Pin connected to left push-button (LOW means button is pushed)
    GPIO pinToggle_; // Pin connected to toggle switch (LOW means button is pushed)
};

#endif // COMPENSATION_IMU_H
