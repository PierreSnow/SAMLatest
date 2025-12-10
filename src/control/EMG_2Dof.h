#ifndef EMG_2DOF_H
#define EMG_2DOF_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "control/algo/lawCEAC.h"
#include "control/algo/lawEMG.h"
#include "control/algo/lawCEAC.h"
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

class EMG_2Dof : public ThreadedLoop, public MqttUser {
public:
    explicit EMG_2Dof(std::shared_ptr<SAM::Components> robot);
    ~EMG_2Dof() override;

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

    HandAction hand_action_ = HandAction::STOP;


    int controlMode_ = 2;  // Default to mode 2


    // Flag to check VIVE listener
    bool checkVIVE_ = false;
    bool ext_limit_ = false;
    bool flex_limit_ = false;

    //double elbow_vel_=0;
    //double wrist_vel_=0;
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

    int above_threshold_counter_mode_ = 0; // counter for emg above threshold
    int threshold_cycles_mode_ = 15; // Number of cycles above threshold to switch

    int above_threshold_counter_handclose_ = 0;
    int threshold_cycles_handclose_ = 10; // Number of cycles above threshold to switch
    int above_threshold_counter_handopen_ = 0;
    int threshold_cycles_handopen_ = 10; // Number of cycles above threshold to switch

    int emg_handopen_threshold_ = 20;
    int emg_handclose_threshold_ = 20;

    double elbow_pos_=0;
    int elbow_gain_ = 18;
    int wrist_gain_ = 90;
    double elbow_vel_ = 0;
    double wrist_vel_ = 0;
    
    LawImu2Dof lawImu_;
    LawCEAC lawCEAC_;
    Socket socket_;

    std::vector<int32_t> emgs_rms_;
};

#endif // EMG_H

