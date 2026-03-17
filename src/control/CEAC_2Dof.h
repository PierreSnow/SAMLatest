#ifndef CEAC_2DOF_H
#define CEAC_2DOF_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawCEAC.h"
#include "control/algo/lawEMG.h"
#include "utils/threaded_loop.h"
#include "utils/interfaces/mqtt_user.h"
#include <array>
#include <fstream>
#include <cmath>
#include <iostream>
#include <vector>
#include <string>
#include <mutex>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

class CEAC_2Dof : public ThreadedLoop, public MqttUser {
public:
    explicit CEAC_2Dof(std::shared_ptr<SAM::Components> robot);
    
    ~CEAC_2Dof() override;

private:
    // Log data
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    // Existing functions
    void SendDataMqtt();
    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    double exec_time;

    int controlMode_ = 2;  // Default to mode 2

    bool go_to_zero_ = false;

    double shoulder_vel_=0;
    double elbow_vel_=0;
    double wrist_vel_=0;
    double wrist_vel_torso_=0; // wrist velocity based on torso IMU
    float euler_torso_[3];
    float euler_humerus_[3];
    double euler_hand_[3];

    double wrist_rot_=0;
    LedStrip::color Led_color_= LedStrip::white;

    LawCEAC lawCEAC_;
    LawEMG lawEMG_;

    WristMode wrist_mode_ = WristMode::CEAC;
    ElbowMode elbow_mode_ = ElbowMode::CEAC;
    HandAction hand_action_ = HandAction::STOP;

    void setEmgMaskOpen(); //(std::string arg);
    void setEmgMaskClose();
    // void reset_humerus_orientation();
    // void return_to_initial_position();
    std::vector<int32_t> emgs_rms_ = {0, 0, 0, 0, 0, 0, 0, 0};
    std::vector<int8_t> MaskOpen_  = {1, 1, 1, 0, 0, 0, 0, 0}; // channels 1,2,3
    std::vector<int8_t> MaskClose_ = {0, 0, 0, 0, 1, 1, 1, 0}; // channels 5,6,7

    uint16_t emgRawValues_[8] = {0};
    uint16_t emgThresholdOpen_  = 3000; // EMG1 (channel 1) threshold to open hand
    uint16_t emgThresholdClose_ = 3000; // EMG0 (channel 0) threshold to close hand

    WristMode previous_wrist_mode_ = WristMode::CEAC;
    ElbowMode previous_elbow_mode_ = ElbowMode::CEAC;


};


#endif // CEAC_H

