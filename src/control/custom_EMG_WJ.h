#ifndef CUSTOM_EMG_WJ
#define CUSTOM_EMG_WJ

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

class custom_EMG_WJ: public ThreadedLoop, public MqttUser {
public:
    explicit custom_EMG_WJ(std::shared_ptr<SAM::Components> robot);
    ~custom_EMG_WJ() override;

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

    double elbow_gain_= 80;
    double wrist_rot_gain_= 80;
    double wrist_dev_gain_= 80;
    
    LedStrip::color Led_color_= LedStrip::white;
    enum active_Joint {elbow_active, wrist_rot_active, wrist_dev_active, hand_active};
    active_Joint active_joint_ = hand_active;

    int above_threshold_counter_mode_ = 0; // counter for emg above threshold
    int threshold_cycles_mode_ = 15; // Number of cycles above threshold to switch

    int above_threshold_counter_handclose_ = 0;
    int threshold_cycles_handclose_ = 10; // Number of cycles above threshold to switch
    int above_threshold_counter_handopen_ = 0;
    int threshold_cycles_handopen_ = 10; // Number of cycles above threshold to switch

    int emg_handopen_threshold = 20;
    int emg_handclose_threshold = 20;

    
    LawImu2Dof lawImu_;
    LawVive lawVive_;

    std::vector<int32_t> emgs_rms;
};

#endif // CUSTOM_EMG_WJ_H

