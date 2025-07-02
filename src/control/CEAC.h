#ifndef CEAC_H
#define CEAC_H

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

class CEAC : public ThreadedLoop, public MqttUser {
public:
    explicit CEAC(std::shared_ptr<SAM::Components> robot);
    ~CEAC() override;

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
    void getQuatIMU();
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
    LedStrip::color Led_color_= LedStrip::white;

    LawImu2Dof lawImu_;
    LawVive lawVive_;
};

#endif // CEAC_H
