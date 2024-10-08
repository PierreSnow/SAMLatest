#ifndef ELBOWLPCCCVIVE_H
#define ELBOWLPCCCVIVE_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"
#include "utils/interfaces/mqtt_user.h"
#include <array>
#include <fstream>
#include <cmath>
#include <iostream>
#include <vector>
#include <string>

class ElbowLpCCCVIVE : public ThreadedLoop, public MqttUser {
public:
    explicit ElbowLpCCCVIVE(std::shared_ptr<SAM::Components> robot);
    ~ElbowLpCCCVIVE() override;

private:
    //log data
    std::ofstream _output_file;
    std::string filename_;
    static const int c_nPrevCopress = 20;  // How many previous timesteps to consider for copress detection
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void InitReferencePositions();
    void CCC_control();
    void handleButtons();
    void LowPassFilter(double fc, double input, double& output);
    void SendDataMqtt();

    void ComputeRelativeTransformation(const VIVE_data_t& data, Eigen::Vector3d& vector_12);

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    double exec_time;

    // Control parameters
    double controlGain_ = 6;
    double deadzoneElbow_ = 2;
    double cutoffFrequencyElbow_ = 0.1;
    double cutoffFrequencyWrist_ = 0.0; 
    double minCutoffFreq = 0;
    double maxCutoffFreq = 1;
    double controlGainWrist_ = 8;
    double deadzoneWrist_ = 2;
    double z_dist_trackers_ = 0;
    double forwardBend_ = 0;
    double sidewaysBend_ = 0;

    // Velocity variables
    double elbowVelocity_ = 0;
    double elbowVelocityRead_ = 0;
    double wristVelocity_ = 0;

    // Reference positions
    double x_ref_;  // Initial x displacement in cm
    double y_ref_;        // Reference z value in cm (updated via low-pass filter)
    double y_t_;
    double x_t_;
    double forwardBend_ref_;
    double forwardBend_ref2_;
    double sidewaysBend_ref_;
    double sidewaysBend_ref2_;

    // Reference positions
    Eigen::Vector3d tracker1_initial_position_;
    Eigen::Vector3d tracker2_initial_position_;
    Eigen::Matrix3d tracker1_initial_rotation_;

    // Filtered variables
    

    // Actions for wrist and hand
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;

    uint16_t handSpeed_ = 4;

    // Flag to check VIVE listener
    bool checkVIVE = false;
};

#endif // ELBOWLPCCCVIVE_H
