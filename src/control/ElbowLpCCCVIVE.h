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

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void InitReferencePositions();
    void CCC_control();
    void LowPassFilter(double input, double& output);
    void SendDataMqtt();

    // Functions to create rotation matrices
    void Rotx(double angle, Eigen::Matrix3d& R);
    void Roty(double angle, Eigen::Matrix3d& R);

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    double exec_time;

    // Control parameters
    double controlGain_ = 6;
    double deadzoneElbow_ = 3;
    double cutoffFrequency_ = 0.1; 
    double minCutoffFreq = 0;
    double maxCutoffFreq = 1;
    double controlGainWrist_ = 8;
    double deadzoneWrist_ = 5;

    // Velocity variables
    double elbowVelocity_ = 0;
    double elbowVelocityRead_ = 0;
    double wristVelocity_ = 0;

    // Reference positions
    double reference_x_;  // Initial x displacement in cm
    double z_ref_;        // Reference z value in cm (updated via low-pass filter)

    // Reference positions
    Eigen::Vector3d tracker1_initial_position_;
    Eigen::Vector3d tracker2_initial_position_;
    Eigen::Matrix3d tracker1_initial_rotation_;

    // Filtered variables
    double filtered_y_displacement_ = 0;

    // Actions for wrist and hand
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;

    uint16_t handSpeed_ = 4;

    // Flag to check VIVE listener
    bool checkVIVE = false;
};

#endif // ELBOWLPCCCVIVE_H
