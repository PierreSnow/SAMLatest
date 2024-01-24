#ifndef AUTOTESTLPREF_H
#define AUTOTESTLPREF_H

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


class AutoTestLpRef : public ThreadedLoop , public MqttUser{
public:
    explicit AutoTestLpRef(std::shared_ptr<SAM::Components> robot);
    ~AutoTestLpRef() override;

private:
    // Toggling active joint is done by pressing both buttons (copress) for 15 consecutive timesteps
    static const int c_nPrevCopress = 20;  // How many previous timesteps to consider for copress detection
    // Colors for indicating current mode with LED strip
    static inline const struct LedStrip::color c_imuModeColor = LedStrip::blue, c_pbModeColor = LedStrip::green;

    void getQuatFromImu();
    void tareImu();
    void updateRefLp();
    void StartLog();
    void LogData();
    void WriteLogHeader();
    void SetCutOffFreqRef();
    void resetBeforeToggle();
    void actionLoopImu();
    void actionLoopPb();
    void driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3> jointActions);
    void changeColor();
    void AutoTest();
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void getQuatFromOpti();
    void tareOpti();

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
    bool b_isImuMode_;  // Whether IMU mode is running (false means push-button mode)
    int cnt_;           // Initialization counter for reference frame calibration
    LawImu2Dof lawImu_;
    LawImu2Dof lawOptiHand_;
    LawImu2Dof lawOptiTool_;
    Eigen::Quaterniond prevOutput_;
    double exec_time;
    double cutoffFrequency; 
    double minCutoffFreq = 0;
    double maxCutoffFreq = 1e-20;
    double tReached_ = 0;
    double AngleDes_ = 0; 
    char ColorDes_ = 'a';
    int Testseq_ = 1;
    bool firstTime_;
    double controlGain_=2;
    bool seqFinished_=false;
    uint8_t absVel_;
    bool logFlag=true;
    bool checkOpti = false;
    bool AutoTestFinished = false;

    // Which joint to put in motion
    int activeJoint_;  // 0: wrist, 1: hand
    // Possible actions for each actuator
    std::array<std::function<void(void)>, 3> wristActions_;   // Wrist: turn right, turn left, stop
    std::array<std::function<void(void)>, 3> handActions_;    // Hand: open, close, stop
    std::array<std::array<std::function<void(void)>, 3>, 2> actionsArray_;
    // Intensity for hand closing speed
    uint16_t handSpeed_ = 4;
    //adding flag for input

    // SFML Window and Shape
    // sf::RenderWindow window_;
    // sf::RectangleShape rectangle_;
    // sf::CircleShape dot_;

    void displayOrientation();
};

#endif // DEMOFDS_H
