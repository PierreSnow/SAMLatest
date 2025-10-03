#ifndef CEAC_2DOF_CHRIS_H
#define CEAC_2DOF_CHRIS_H

#include "sam/sam.h"
#include "control/algo/lawimu_wrist.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include "control/algo/lawvive.h"
#include <fstream>
#include <array>
#include <map>

#include "utils/socket.h"
#include "control/algo/lawEMG.h"

class CEAC_2Dof_Chris : public ThreadedLoop, public MqttUser {
public:
    // Parameters for EMG acquisition
    static const int c_nElectrodes = 8;
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, c_nElectrodes>
    c_emgTh = { 4000, 4000, 3000, 2500, 1700, 2500, 2500, 2500 };
    static inline const std::array<double, c_filterOrder + 1>
    c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };

    explicit CEAC_2Dof_Chris(std::shared_ptr<SAM::Components> robot);
    ~CEAC_2Dof_Chris() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void initIMU();

private:
    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    // Global set of four grips, available with double contractions
    static inline const std::array<TaskaHand::GRIP, 4>
    c_gripGlobalSet = { TaskaHand::GRIP::GRIP_OPPOSITION,  // Stack cups, grab door handle, carry pan
                        TaskaHand::GRIP::GRIP_CUSTOM3,     // Wire: Grab handle of loop tool
                        TaskaHand::GRIP::GRIP_CUSTOM5,     // Clothes: Grab clothespin
                        TaskaHand::GRIP::GRIP_CUSTOM2 };   // Sweep: Grasp tiny objects

    // Color map to indicate which grip pattern is active 
    static inline const std::map<TaskaHand::GRIP, LedStrip::color>
    c_gripColorMap = { {c_gripGlobalSet[0], LedStrip::green},
                       {c_gripGlobalSet[1], LedStrip::yellow},
                       {c_gripGlobalSet[2], LedStrip::purple},
                       {c_gripGlobalSet[3], LedStrip::blue} };

    // Task-specific grip profiles, available with wrist buttons
    static inline const std::array<TaskaHand::GRIP, 2>
        c_gripProfileBottle = { TaskaHand::GRIP::GRIP_CUSTOM4, c_gripGlobalSet[0] },      // Red
        c_gripProfileCup =    { TaskaHand::GRIP::GRIP_CUSTOM1, c_gripGlobalSet[0] },      // White
        c_gripProfileSweep =  { c_gripGlobalSet[3], TaskaHand::GRIP::GRIP_CLOSEPINCER };  // Blue

    void readAllADC();
    void changeGripPattern(TaskaHand::GRIP grip);
    void updateColorCode(TaskaHand::GRIP grip);
    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void processTouch();
    void changeTouch();
    void LowPassFilter(double fc, double input, double& output);
    void quat_to_euler(const double* quat, double* euler);

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;

    LawIMU_wrist lawImu_;
    int cntImu_;
    Param<int> lambdaW_;
    Param<double> thresholdW_;

    uint16_t emgValues_[c_nElectrodes];

    std::ifstream paramFile_;
    std::ofstream file_;

    LawVive lawVive_;

    double p_prono_CEAC_=5;
    double deadzoneWristRot_=1;
    double cutoffFrequencyWrist_=0.05;

    double elbow_vel_;
    double wrist_vel_;

    float euler_ref_CEAC_torso_[3];
    double euler_ref_CEAC_hand_[3];

    bool useTouchSensor_ = false;

    int waiter = 0;
    bool has_waited = true;
    LedStrip::color Led_color_= LedStrip::white;

    Socket socket_;
    bool emg_flag_ = 0; // 0: no remote, 1: remote connected
    double addEmgFactor_ = 3;

    void addEMG();

    // new state machine-related
    // seperate 
    LawEMG lawEMG_elbow_;
    std::vector<int8_t> MaskElbowExtend_ = {0, 0, 0, 0, 1, 0, 0, 0}; 
    std::vector<int8_t> MaskElbowFlex_ = {0, 0, 1, 0, 0, 0, 0, 0};
    WristMode elbow_wrist_mode_ = WristMode::CEAC;
    ElbowMode elbow_elbow_mode_ = ElbowMode::CEAC;
    HandAction elbow_hand_action_ = HandAction::STOP;

    LawEMG lawEMG_wrist_;
    std::vector<int8_t> MaskWristProno_ = {0, 0, 0, 1, 0, 0, 0, 0}; 
    std::vector<int8_t> MaskWristSupna_ = {0, 0, 0, 0, 0, 1, 0, 0};
    WristMode wrist_wrist_mode_ = WristMode::CEAC;
    ElbowMode wrist_elbow_mode_ = ElbowMode::CEAC;
    HandAction wrist_hand_action_ = HandAction::STOP;

    LawEMG lawEMG_7_8_;
    std::vector<int8_t> Mask7_ = {0, 0, 0, 0, 0, 0, 1, 0}; 
    std::vector<int8_t> Mask8_ = {0, 0, 0, 0, 0, 0, 0, 1};
    WristMode _7_8_wrist_mode_ = WristMode::CEAC;
    ElbowMode _7_8_elbow_mode_ = ElbowMode::CEAC;
    HandAction _7_8_hand_action_ = HandAction::STOP;
    // in setup: set masks for lawEMG for different joints

};

#endif // CEAC_2Dof_Chris_H
