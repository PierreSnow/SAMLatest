#ifndef CEAC_3DOF_H
#define CEAC_3DOF_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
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

class CEAC_3Dof : public ThreadedLoop, public MqttUser {
public:
    explicit CEAC_3Dof(std::shared_ptr<SAM::Components> robot);
    ~CEAC_3Dof() override;

private:
    // Log data
    std::ofstream _output_file;
    std::string filename_;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    // Existing functions
    void handleButtons();
    void LowPassFilter(double fc, auto input, auto& output);
    void SendDataMqtt();
    void getForarmDeviation();
    void CheckLimitElbow();
    static VIVE_data_t getVIVEData();

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    double exec_time;


    int controlMode_ = 2;  // Default to mode 2


    // Flag to check VIVE listener
    bool checkVIVE_ = false;
    bool ext_limit_ = false;
    bool flex_limit_ = false;

    double elbow_vel_=0;
    double wrist_vel_=0;
    double flex_vel_=0;
    double wrist_vel_torso_=0; // wrist velocity based on torso IMU
    double wrist_vel_combined_=0;
    float euler_torso_[3];
    float euler_ref_CEAC_torso_[3];
    double euler_hand_[3];
    double euler_ref_CEAC_hand_[3];
    double euler_ref_stab_hand_[3];

    double q_hand_[4];
    float q_torso_[4];
    Eigen::Quaterniond q_hand_relative_;

    double p_prono_stab_=2;
    double p_flex_=-600;
    double p_flex2_=-3;
    double p_flex_stab_=4;
    double p_prono_CEAC_=1;
    double p_prono_CEAC2_=0;
    double deadzoneWristRot_=2;
    double deadzoneWristRot2_=5;
    double cutoffFrequencyWrist_=0.05;
    double cutoffFrequencyWrist2_=0.05;
    double fc_hip_ = 0.05;
    double fc_wrist_flex_ = 0.15;
    double hip_pos_[3];
    double hip_pos_ref_[3]; 
    double wrist_rot_=0;
    double wrist_flex_=0;
    LedStrip::color Led_color_= LedStrip::white;
    enum Mode {Mode_CEAC, Mode_stab};
    Mode mode_ = Mode_CEAC;
    int stab_=0; // 0 no stabilization, 1 stabilization

    int above_threshold_counter_mode_ = 0; // counter for emg above threshold
    int threshold_cycles_mode_ = 10; // Number of cycles above threshold to switch

    int above_threshold_counter_handclose_ = 0;
    int threshold_cycles_handclose_ = 10; // Number of cycles above threshold to switch
    int above_threshold_counter_handopen_ = 0;
    int threshold_cycles_handopen_ = 10; // Number of cycles above threshold to switch

    int emg_handopen_threshold = 20;
    int emg_handclose_threshold = 20;

    int tracker_id = 0;

    LawImu2Dof lawImu_;
    LawCEAC lawCEAC_;
    LawEMG lawEMG_;

    WristMode wrist_mode_ = WristMode::CEAC;
    ElbowMode elbow_mode_ = ElbowMode::CEAC;
    HandAction hand_action_ = HandAction::STOP;

    std::vector<int32_t> emgs_rms;
    void keepHemisphere(Eigen::Quaterniond& q, const Eigen::Quaterniond& q_prev);
    double wrapPi(double x);

    void setEmgMaskOpen(); //(std::string arg);
    void setEmgMaskClose();
    std::vector<int32_t> emgs_rms_;
    std::vector<int8_t> MaskOpen_  = {1, 1, 1, 0, 0, 0, 0, 0}; // channels 1,2,3
    std::vector<int8_t> MaskClose_ = {0, 0, 0, 0, 1, 1, 1, 0}; // channels 5,6,7


};

#endif // CEAC_H

