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
#include <mutex>

class ElbowLpCCCVIVE : public ThreadedLoop, public MqttUser {
public:
    explicit ElbowLpCCCVIVE(std::shared_ptr<SAM::Components> robot);
    ~ElbowLpCCCVIVE() override;

private:
    // Log data
    std::mutex vive_mutex_;  // Add mutex for VIVE access
    static constexpr int MAX_CONSECUTIVE_ERRORS = 5;
    int consecutive_errors = 0;
    std::ofstream _output_file;
    std::string filename_;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    // Existing functions
    void InitReferencePositions();
    void handleButtons();
    void LowPassFilter(double fc, double input, double& output);
    void SendDataMqtt();
    void computeRollPitchYaw( int trackerIndex, double &pitch, double &roll, double &yaw);
    // Compute relative transformation
    void ComputeRelativeTransformation(double &x, double &y, double &z);
    void getVIVEData();
    void CheckLimitElbow();
    // **Add new functions for control modes**
    void setMode(int mode);
    void CCC_control_Mode1();
    void CCC_control_Mode2();
    void CCC_control_Mode3();
    void CCC_control_Mode4();

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    double exec_time;

    // Control parameters
    double controlGain_ = 3;
    double controlGainWrist_ = 0;
    double deadzoneElbow_ = 2;
    double deadzoneWrist_ = 2;
    double cutoffFrequencyElbow_ = 0.1;
    double cutoffFrequencyWrist_ = 0.0; 
    double minCutoffFreq = 0;
    double maxCutoffFreq = 10;

    // Elbow variables
    double elbow_pos_ = 0;
    // Velocity variables
    double elbowVelocity_ = 0;
    double elbowVelocityRead_ = 0;
    double wristVelocity_ = 0;

    // Reference positions and variables
    double x_ref_ = 0.0;  // Initial x displacement in cm
    double y_ref_ = 0.0;  // Reference y value in cm
    double x_t_ = 0.0;
    double y_t_ = 0.0;
    double z_0 = 0.0;
    double z_t_ = 0.0;
    double z_ref_ = 0.0;
    double z_dist_trackers_ = 1.0;  // Initialize to prevent division by zero
    double forwardBend_ = 0;
    double forwardBend_ref_ = 0;
    double forwardBend_ref2_ = 0;
    double sidewaysBend_ = 0;
    double sidewaysBend_ref_ = 0;
    double sidewaysBend_ref2_ = 0;

    int controlMode_ = 2;  // Default to Mode 2
    int buttonMode_ = 1; // Default to mode 1
    double roll_reference_ = 0.0;
    double pitch_reference_ = 0.0; //not used for now
    double yaw_reference_ = 0.0;
    double roll_ = 0.0;
    double pitch_ = 0.0; //not used for now
    double yaw_ = 0.0;
    double initial_roll_reference_ = 0.0;
    double initial_y_reference_ = 0.0;
    Eigen::Isometry3d T_initial_; // Store initial transformation
    Eigen::Quaterniond q_control;
    Eigen::Vector3d t_control;
    Eigen::Quaterniond q_ref;
    Eigen::Vector3d t_ref;

    // Actions for wrist and hand
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;

    uint16_t handSpeed_ = 4;

    // Flag to check VIVE listener
    bool checkVIVE = false;
    bool ext_limit_ = true;
    bool flex_limit_ = true;
};

#endif // ELBOWLPCCCVIVE_H
