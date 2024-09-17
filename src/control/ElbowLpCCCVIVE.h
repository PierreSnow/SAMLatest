#ifndef ElbowLpCCCVIVE_H
#define ElbowLpCCCVIVE_H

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


class ElbowLpCCCVIVE : public ThreadedLoop , public MqttUser{
public:
    explicit ElbowLpCCCVIVE(std::shared_ptr<SAM::Components> robot);
    ~ElbowLpCCCVIVE() override;

private:
    // Toggling active joint is done by pressing both buttons (copress) for 15 consecutive timesteps
    static const int c_nPrevCopress = 20;  // How many previous timesteps to consider for copress detection
    // Colors for indicating current mode with LED strip
    static inline const struct LedStrip::color c_imuModeColor = LedStrip::blue, c_pbModeColor = LedStrip::green;

    void SetCutOffFreqRef();
    void changeColor();
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    void VelocityController();
    void GetAngleFromOpti();
    void InitAngleFromOpti();
    void LowPassRef();
    void SendDataMqtt();
    void RotxJul(double angle);
    void RotyJul(double angle);
    void RotzJul(double angle);


    size_t testIndex = 0;  // Index for the current test configuration
    int angleIndex = 0; // Current index in the angles array
    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    //log data
    std::ofstream _output_file;
    std::string filename_;
    
    // IMU control
    bool b_useExternalImu;
    Eigen::Quaterniond quatRecord_;
    Eigen::Quaterniond quatRecordOptiTool_;
    Eigen::Quaterniond quatRecordOptiHand_;
    LawImu2Dof lawOptiHand_;
    LawImu2Dof lawOptiTool_;
    Eigen::Quaterniond prevOutput_;
    Eigen::Vector3d base_hipPosition_;
    Eigen::Matrix3d base_HipRotMat_hip;
    Eigen::Matrix3d base_R_hip;
    Eigen::Matrix3d hip_R_base;
    Eigen::Matrix3d hip_R_init;
    Eigen::Matrix3d ref_R_base;
    Eigen::Matrix3d ref_R_hip;
    Eigen::Matrix3d ref_R_init;
    Eigen::Matrix3d init_R_base;
    Eigen::Matrix3d init_R_hip;
    Eigen::Matrix3d init_R_ref;
    Eigen::Matrix3d base_R_ref;
    Eigen::Matrix3d base_R_init;
    Eigen::Matrix3d hip_Ry_ref;
    Eigen::Matrix3d ref_Rx_hip;
    Eigen::Matrix3d ref_Rz_hip;
    Eigen::Quaterniond HipQuat;
    Eigen::Vector3d base_sternumPosition_;
    Eigen::Vector3d hip_sternumPosition_;
    Eigen::Vector3d ref_sternumPosition_;
    

    double exec_time;
    double controlGain_=6;
    double deadzoneELbow_=3;
    double cutoffFrequency_=0.1; 
    double minCutoffFreq = 0;
    double maxCutoffFreq = 1;
    double tReached_ = 0;
    double AngleDes_ = 0; 
    char ColorDes_ = 'a';
    int Testseq_ = 1;
    bool firstTime_;
    double controlGainWrist_=8;
    bool seqFinished_=false;
    double elbowVelocity_;
    double elbowVelocityRead;
    double wristVelocity_;
    bool logFlag=true;
    bool checkOpti = false;
    bool AutoTestFinished = false;
    Eigen::Vector3d hipToSternum_;
    Eigen::Vector3d hipToSternumRef_;
    double UpperBodyBend_;
    double UpperBodySideBend_;
    double UpperBodyRef_;
    double epsilonElbow_;
    double epsilonWirst_;
    double deadzoneWrist_=5;
    double offset_y;
    double UpperBodySideBend_offset;

    // Which joint to put in motion
    int activeJoint_;  // 0: wrist, 1: hand
    // Possible actions for each actuator
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;
    // Intensity for hand closing speed
    uint16_t handSpeed_ = 4;
    //adding flag for input

};

#endif // DEMOFDS_H
