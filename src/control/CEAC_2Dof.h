#ifndef CEAC_2DOF_H
#define CEAC_2DOF_H

#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawCEAC.h"
#include "control/algo/lawEMG2.h"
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
    LawEMG2 lawEMG2_;

    WristMode wrist_mode_ = WristMode::CEAC;
    ElbowMode elbow_mode_ = ElbowMode::CEAC;
    double nominalElbowForwardGain_ = 4.0;

    void setEmgMaskOpen(); //(std::string arg);
    void setEmgMaskClose();
    // void reset_humerus_orientation();
    // void return_to_initial_position();
    uint16_t emgRawValues_[8] = {0};

    WristMode previous_wrist_mode_ = WristMode::CEAC;
    ElbowMode previous_elbow_mode_ = ElbowMode::CEAC;

    Socket socket_;
    std::vector<std::byte> buf = {std::byte(1), std::byte(1), std::byte(1), std::byte(1), std::byte(1), std::byte(1)}; // initialize with all 1s (no buttons pressed)
    int noDataCounter_ = 0;  // Track consecutive iterations with no valid data

    void simulateEMG_Remote(uint16_t* values); //(std::string arg);

    // Non-blocking boost beep sequence.
    enum class BoostBeepState {
        IDLE,
        WAIT_NEXT_SHORT_BEEP,
        WAIT_BOOST_START,
    };

    void updateBoostBeepSequence(double dt, bool startAnnouncement, bool boostStarted);

    void printQuaternionsAndAnatomicalAngles();


    BoostBeepState boostBeepState_ = BoostBeepState::IDLE;
    double boostBeepTimerSec_ = 0.0;
    int boostShortBeepsRemaining_ = 0;

    // Easy-to-tune boost audio feedback parameters.
    int boostShortBeepsCount_ = 4;
    double boostBeepPauseSec_ = 0.4;
    int boostBeepToneHz_ = 2000;
    int boostActivationLongBeepFreqHz_ = 3000;

    bool boostPending_ = false;
    bool boostActive_ = false;

};


#endif // CEAC_H

