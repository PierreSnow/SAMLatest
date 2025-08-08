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

class CEAC_2Dof_Chris : public ThreadedLoop, public MqttUser {
public:
    // Parameters for EMG acquisition
    static const int c_nElectrodes = 8;
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, c_nElectrodes>
    c_emgTh = { 4000, 4000, 3000, 2500, 1700, 2500, 2500, 2500 }; // Christophe: 6 stronger than 4,  -> adjust thresholds?!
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
    void modeEvalMyoPosture(int16_t emgBiceps, int16_t emgTriceps, int16_t wristButtonsLevel);
    void processWristMotion(int16_t emgWrs4, int16_t emgWrs6, int16_t wristButtonsValue);
    void processElbowMotion(int16_t emgElb3, int16_t emgElb5, int16_t wristButtonsValue);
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

    float euler_torso_[3];
    double euler_hand_[3];

    bool useTouchSensor_ = false;

    int waiter = 0;
    bool has_waited = true;
    LedStrip::color Led_color_= LedStrip::white;

    // State machine for contraction detection
    enum CocontrState { cocontr_idle, cocontr_first_high, cocontr_hold, cocontr_low_again, cocontr_second_high, cocontr_short_hold, cocontr_again_low_again};
    CocontrState cocontr_state_ = cocontr_idle;
    int currStateDuration_ = 0;
    
    int emgTh_decay_ = 1000;
    int emgTh_min_ = 500;
    
    // EMG threshold logic
    //int emg_threshold_ = 120;
    //int original_emg_threshold_ = 120;


    static inline std::array<uint16_t, c_nElectrodes>
    // Christophe: 6 is stronger than 4,  -> adjusted thresholds for temp thresholds
    temp_c_emgTh_ = { 4000, 4000, 3000, 2300, 1700, 2700, 2500, 2500 }; // { 4000, 4000, 3000, 2500, 1700, 2500, 2500, 2500 }; // to alter thresholds at runtime

    // Reference and current arm orientation
    double euler_arm_[3] = {0.0, 0.0, 0.0};
    double euler_ref_STAB_arm_[3] = {0.0, 0.0, 0.0};
    double euler_ref_CEAC_arm_[3] = {0.0, 0.0, 0.0};

    // Wrist mode
    enum WristMode { wrist_mode_CEAC = 0, wrist_mode_STAB = 1 };
    WristMode wrist_mode_ = wrist_mode_STAB; // STAB; // wrist_mode_CEAC;

    // highest level state machine for switching between myo and posture based control
    enum MyoPostureState {posture_control, myo_control};
    MyoPostureState myo_posture_state_ = posture_control;

    // State durations
    int contractMinDuration = 2;
    int contractMaxDuration = 6;
    int releaseMinDuration = 2;
    int releaseMaxDuration = 8;

    bool CEAC_direction_ = 0;

    double wrist_vel_stab_gain_ = 1;

    double prev_euler_hand_0_ = 0.0;

};

#endif // CEAC_2Dof_Chris_H
