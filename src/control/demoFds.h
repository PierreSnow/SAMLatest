#ifndef DEMOFDS_H
#define DEMOFDS_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"
#include <array>


class DemoFDS : public ThreadedLoop {
public:
    explicit DemoFDS(std::shared_ptr<SAM::Components> robot);
    ~DemoFDS() override;

private:
    // Duration of initialization phase: how many timesteps to use to compute IMU reference frame
    static const int c_bufferSizeImu = 10;
    // Conversion factors to get angular positions in rad from encoder outputs
    static constexpr double c_encoderPronoSupGain = 1000. * 180. / M_PI, c_encoderFlexExtGain = 8500. * 180. / M_PI;
    // Toggling active joint is done by pressing both buttons (copress) for 15 consecutive timesteps
    static const int c_nPrevCopress = 15;  // How many previous timesteps to consider for copress detection
    // Colors for indicating current mode with LED strip 
    static LedStrip::color s_imuModeColor, s_pbModeColor;

    void getQuatFromImu();
    void tareImu();
    void displayPin();
    void resetBeforeToggle();
    void actionLoopImu();
    void actionLoopPb();
    void driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3>);

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    // IMU control
    std::unique_ptr<BNO055> imuDevice_;
    Eigen::Quaterniond quatRecord_;
    bool b_isImuMode_;  // Whether IMU mode is running (false means push-button mode)
    int cnt_;           // Initialization counter for reference frame calibration
    LawImu2Dof lawImu_;
    double lambdaLawImu_;
    double threshLawImu_;

    // Which joint to put in motion
    int activeJoint_;  // 0: wrist. 1: hand. 2: flexor
    int nJoints_;      // 3 if flexor is available, 2 otherwise
    // Possible actions for each actuator
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::function<void(void)>, 3> flexorActions_;  // Flexor: turn right, turn left, stop
    std::array<std::array<std::function<void(void)>, 3>, 3> actionsArray_;

    // Input pins to read buttons state (LOW means button is pushed)
    GPIO pinRight_;  // Right push-button
    GPIO pinLeft_;   // Left push-button
    GPIO pinMode_;   // Toggle switch
};

#endif // DEMOFDS_H
