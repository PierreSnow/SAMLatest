#ifndef CEAC_ELB_SWITCH_H
#define CEAC_ELB_SWITCH_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "control/algo/lawvive.h"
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

class CEAC_elb_switch : public ThreadedLoop, public MqttUser {
public:
    explicit CEAC_elb_switch(std::shared_ptr<SAM::Components> robot);
    ~CEAC_elb_switch() override;

    // Parameters for EMG acquisition
    static const int c_nElectrodes = 8;
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 6; //3;
    static inline const std::array<double, c_filterOrder + 1>
    c_filterCoef = { 0.1, 0.1, 0.2, 0.2, 0.2, 0.1, 0.1}; //{ 0.1881, 0.3428, 0.3428, 0.1881 };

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

    void processEMG(int emg_sum);

    void setEmgMaskOpen(); //(std::string arg);
    void setEmgMaskClose();

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
    double exec_time;


    int controlMode_ = 2;  // Default to mode 2, see lawVive


    // Flag to check VIVE listener
    bool checkVIVE_ = false;
    bool ext_limit_ = false;
    bool flex_limit_ = false;

    double elbow_vel_=0;
    double wrist_vel_=0;
    double wrist_vel_torso_=0; // wrist velocity based on torso IMU
    double wrist_vel_combined_=0;
    float euler_torso_[3];
    float euler_ref_CEAC_torso_[3];
    // double euler_hand_[3]; // moved downstairs, now called arm
    // double euler_ref_CEAC_hand_[3]; // moved downstairs, now called arm
    // double euler_ref_stab_hand_[3];
    double p_prono_stab_=15;
    double p_prono_CEAC_=5;
    double p_prono_CEAC2_=8;
    double deadzoneWristRot_=1;
    double deadzoneWristRot2_=5;
    double cutoffFrequencyWrist_=0.05;
    double cutoffFrequencyWrist2_=0.05;

    double original_cutoffFrequencyElbow_ = 0.1;
    double original_controlGainElbow_ = 3;
    
    LedStrip::color Led_color_= LedStrip::white;
    enum elb_Mode {elb_Mode_CEAC, elb_Mode_AntiCEAC};
    elb_Mode elb_mode_ = elb_Mode_CEAC;
    int above_threshold_counter_mode_ = 0; // counter for emg above threshold
    int threshold_cycles_mode_ = 15; // Number of cycles above threshold to switch

    enum DoubleInputState {doubleInp_idle, doubleInp_first_high, doubleInp_mid_low, doubleInp_second_high, doubleInp_end_low};
    DoubleInputState double_input_state_ = doubleInp_idle;
    int double_input_counter_ = 0;
    const int min_cycles_high = 10;
    const int min_cycles_low = 10;

    enum HandMode {hand_mode_OPEN, hand_mode_CLOSE, hand_mode_OFF};
    HandMode hand_mode_ = hand_mode_OPEN;

    enum WristMode {wrist_mode_CEAC, wrist_mode_STAB, wrist_mode_OFF};
    WristMode wrist_mode_ = wrist_mode_CEAC;
    double euler_ref_CEAC_arm_[3];
    double euler_ref_STAB_arm_[3];
    double euler_arm_[3];

    bool elbow_active_ = true; 

    enum ElbowMode {elbow_mode_CEAC, elbow_mode_CCC, elbow_CECC};
    ElbowMode elbow_mode_ = elbow_mode_CEAC;
    // this fails to properly depict the case where one has permanently
    // switched to CECC and then accesses temporary CCC, which in return leads to
    // an inverse CCC mode, which is not exisitng in this enum.

    // EMG calibration
    std::vector<int8_t> MaskOpen_  = {1, 1, 1, 0, 0, 0, 0, 0}; // channels 1,2,3
    std::vector<int8_t> MaskClose_ = {0, 0, 0, 0, 1, 1, 1, 0}; // channels 5,6,7

    int above_threshold_counter_handclose_ = 0;
    int threshold_cycles_handclose_ = 10; // Number of cycles above threshold to switch
    int above_threshold_counter_handopen_ = 0;
    int threshold_cycles_handopen_ = 10; // Number of cycles above threshold to switch

    int emg_handopen_threshold = 20;
    int emg_handclose_threshold = 20;


    // cybathlon.h adoption starts here
    enum Cocontr_state {cocontr_idle, cocontr_first_high, cocontr_low_again, cocontr_second_high, cocontr_again_low_again, cocontr_hold, cocontr_short_hold}; 
    Cocontr_state cocontr_state_ = cocontr_idle;

    int currStateDuration = 0;

    int c_nElectrodes_ = 8; // Number of electrodes

    LawImu2Dof lawImu_;
    LawVive lawVive_;

    int emg_threshold_ = 120; // Threshold for EMG signal to trigger state change
    int original_emg_threshold_ = 120; // so that emg_threshold can be dynamically changed
    double emg_threshold_decay_ = 35; // 0.95; // factor of exponential decay for cocontr-hold signal, best around 0.95
    // int emg_threshold_min_ = 35;


    std::vector<int32_t> emgs_rms_;

    bool print_emg_sum_ = 0;
};


#endif // CEAC_ELB_SWITCH_H

