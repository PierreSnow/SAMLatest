#ifndef WK_REMOTE_2DOF_H
#define WK_REMOTE_2DOF_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "control/algo/lawvive.h"
#include "utils/threaded_loop.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/socket.h"
#include <array>
#include <fstream>
#include <cmath>
#include <iostream>
#include <vector>
#include <string>
#include <mutex>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

class wk_remote_2dof: public ThreadedLoop, public MqttUser {
public:
    explicit wk_remote_2dof(std::shared_ptr<SAM::Components> robot);
    ~wk_remote_2dof() override;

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
    double wrist_vel_torso_=0; // wrist velocity based on torso IMU
    double wrist_vel_combined_=0;
    float euler_torso_[3];
    float euler_ref_EMG_torso_[3];
    double euler_hand_[3];
    double euler_ref_EMG_hand_[3];
    double euler_ref_stab_hand_[3];
    double p_prono_stab_=15;
    double p_prono_EMG_=5;
    double p_prono_EMG2_=0;
    double deadzoneWristRot_=1;
    double deadzoneWristRot2_=5;
    double cutoffFrequencyWrist_=0.05;
    double cutoffFrequencyWrist2_=0.05;
    
    LedStrip::color Led_color_= LedStrip::white;
    enum Mode {Mode_EMG, Mode_stab};
    Mode mode_ = Mode_EMG;

    bool wrist_active_ = true;
    bool hand_active_ = true;
    bool hand_myo_ = false;

    int above_threshold_counter_mode_ = 0; // counter for emg above threshold
    int threshold_cycles_mode_ = 15; // Number of cycles above threshold to switch

    int above_threshold_counter_handclose_ = 0;
    int threshold_cycles_handclose_ = 10; // Number of cycles above threshold to switch
    int above_threshold_counter_handopen_ = 0;
    int threshold_cycles_handopen_ = 10; // Number of cycles above threshold to switch

    int emg_handopen_threshold = 30;
    int emg_handclose_threshold = 20;

    enum HandMode {hand_mode_OPEN, hand_mode_CLOSE, hand_mode_OFF};
    HandMode hand_mode_ = hand_mode_OPEN;

    double euler_arm_[3];
    
    LawImu2Dof lawImu_;
    LawVive lawVive_;
    Socket socket_;

    std::vector<int32_t> emgs_rms_;

    // to add: grasping enable (fil de fer)
    // to add: wrist enable (vertical reach)
};

#endif // WK_REMOTE_2DOF_H
