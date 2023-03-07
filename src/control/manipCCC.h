#ifndef MANIPCCC_H
#define MANIPCCC_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"
#include <array>


class ManipCCC : public ThreadedLoop {
public:
    explicit ManipCCC(std::shared_ptr<SAM::Components> robot);
    ~ManipCCC() override;

private:
    // How many timesteps are used to compute IMU reference frame
    static const int c_bufferSizeImu = 10;
    // Conversion factors to get angular positions in rad from encoder outputs
    static constexpr double c_encoderPronoSupGain = 1000. * 180. / M_PI, c_encoderFlexExtGain = 8500. * 180. / M_PI;
    // Colors for indicating current mode with LED strip 
    static LedStrip::color s_1DoFColor, s_2DoFColor;

    void getQuatFromImu();
    void tareImu();
    void resetBeforeToggle();
    void actionLoop();

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    // IMU control
    std::unique_ptr<BNO055> imuDevice_;
    Eigen::Quaterniond quatRecord_;
    bool b_is1DoFMode_;  // Which CCC mode is running
    int cnt_;            // Initialization counter for reference frame calibration
    LawImu2Dof lawImu_;
    double lambdaLawImu_;
    double threshLawImu_;

    GPIO pinMode_;   // Toggle switch
};

#endif // MANIPCCC_H
