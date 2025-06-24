#ifndef CEAC_2DOF_H
#define CEAC_2DOF_H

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

class CEAC_2Dof : public ThreadedLoop, public MqttUser {
public:
    explicit CEAC_2Dof(std::shared_ptr<SAM::Components> robot);
    ~CEAC_2Dof() override;

private:
    // Log data
    std::ofstream _output_file;
    std::string filename_;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    // Existing functions
    void handleButtons();
    void LowPassFilter(double fc, double input, double& output);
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
    double euler_[3];
    double euler_ref_CEAC_[3];
    double euler_ref_stab_[3];
    double p_prono_stab_=15;
    double p_prono_CEAC_=5;
    double deadzoneWristRot_=1;
    double cutoffFrequencyWrist_=0;
    
    LedStrip::color Led_color_= LedStrip::white;
    enum Mode {Mode_CEAC, Mode_stab};
    Mode mode_ = Mode_CEAC;

    // --- quick window-based EMG handling ---
    std::array<std::array<int32_t,8>,20> emg_window_{};  // 20 × 10 ms ≈ 200 ms
    size_t emg_idx_ = 0;
    bool   emg_full_ = false;
    
    enum Gesture { NONE, HAND_OPEN, HAND_CLOSE, MODE_SWITCH };
    Gesture classifyGesture(const std::array<double,8>& mav);
    void handleModeSwitch();
    void handleHandClose();
    void handleHandOpen();

    LawImu2Dof lawImu_;
    LawVive lawVive_;
};

#endif // CEAC_H

