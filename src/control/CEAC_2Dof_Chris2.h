#ifndef CEAC_2DOF_CHRIS2_H
#define CEAC_2DOF_CHRIS2_H

#include "sam/sam.h"
#include "control/algo/lawimu2dof.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include "control/algo/lawCEAC.h"
#include "control/algo/lawEMG.h"
#include <fstream>
#include <array>
#include <vector>
#include <map>

#include "utils/socket.h"

class CEAC_2Dof_Chris2 : public ThreadedLoop, public MqttUser {
public:
    struct GripSetting {
        TaskaHand::GRIP grip;
        LedStrip::color col;
        int moveSpeedBase;
        int moveSpeedAdd;
        bool isCccActive;
    };

    // Settings map attributing a color and speed to each relevant grip pattern
    static inline const std::map<std::string, GripSetting>
        c_gripMap = { {"bottle", {TaskaHand::GRIP::CUSTOM4, LedStrip::red, 9, 0, false} },        // Bottles
                      {"oppos", {TaskaHand::GRIP::OPPOSITION, LedStrip::green, 1, 5, false} },    // Kitchen
                      {"thumb", {TaskaHand::GRIP::CUSTOM5, LedStrip::purple, 1, 5, false} },      // Dishes
                      {"pincer", {TaskaHand::GRIP::CLOSEPINCER, LedStrip::blue, 1, 5, false} },   // Laundry
                      {"wireMyo", {TaskaHand::GRIP::CUSTOM3, LedStrip::yellow, 9, 0, false} },    // Wire
                      {"wireCcc", {TaskaHand::GRIP::CUSTOM3, LedStrip::white, 9, 0, true} },
                      {"gobelet", {TaskaHand::GRIP::CUSTOM1, LedStrip::cyan, 9, 0, false} },      // Cup stacking
                      {"sweep", {TaskaHand::GRIP::CUSTOM2, LedStrip::orange, 1, 0, false} } };    // Clean Sweep

    // Parameters for EMG acquisition
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, 8>
        c_emgTh = { 5000, 4000, 3000, 2500, 1700, 2500, 3000, 3000 };  // BIC, TRIC, ...

    static inline const std::array<double, c_filterOrder + 1>
        c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };

    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    explicit CEAC_2Dof_Chris2(std::shared_ptr<SAM::Components> robot);
    ~CEAC_2Dof_Chris2() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static const bool c_useLedMatrix = true;
    static const int c_period = 40;  // [ms]

    // Strategy-specific grip sequences
    // User goes through them with wrist buttons or double contractions
    static inline const std::vector<std::string>
        c_gripSeqFast = { "oppos",
                          "pincer",         // Laundry
                          "thumb",                      // Dishes
                          "wireMyo",        // Wire
                          "gobelet",           // Cup stacking
                          "sweep" };                    // Clean sweep
    static inline const std::vector<std::string>
        c_gripSeqShow = { "thumb",
                          "gobelet",
                          "pincer",
                          "sweep",
                          "oppos" };

    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void changeGripPattern(std::string gripCode);
    void updateLeds(std::vector<uint32_t> levels = {});
    void readAllADC();
    void printAllDurations();
    // CAPACITIVE SENSORS [deprecated 09/2022]
    void processTouch();

    clock::time_point startTime_;
    std::ofstream file_;

    std::shared_ptr<SAM::Components> robot_;
    std::vector<LedStrip::color> braceletColors_;

    uint16_t emgValues_[8];
    // The activation string stores the indices (as digit characters) of all
    // currently active muscle sites, according to EMG thresholds and margins.
    // N.B. muscle sites can be active even if corresponding joints are not moving
    std::string activationStr_;

    bool b_elbowPriority_ = true;
    SAM::Joints::State elbowState_ = SAM::Joints::STOP,
                       pronosupState_ = SAM::Joints::STOP,
                       handState_ = SAM::Joints::STOP;

    std::vector<std::string> gripSeq_ = c_gripSeqFast;  // Currently active grip sequence
    unsigned int gripSeqIndex_;                         // Index of current grip pattern [0-9]
    TaskaHand::GRIP currentGrip_;
    int gripSpeedBase_, gripSpeedAdd_;

    bool b_isWristCccActive_ = false,
         b_toggleCccNext_ = false;
    Eigen::Quaterniond quatForearm_;
    LawImu2Dof lawImu_;

    // NEW CEAC
    double p_prono_CEAC_=5;
    double deadzoneWristRot_=1;
    double cutoffFrequencyWrist_=0.05;

    double elbow_vel_;
    double wrist_vel_;

    LedStrip::color Led_color_= LedStrip::white;
    
    float euler_torso_[3];
    float euler_ref_CEAC_torso_[3];
    float euler_hand_[3];
    float euler_ref_CEAC_hand_[3];
    float euler_ref_stab_hand_[3];
    LawCEAC lawCEAC_;
    LawEMG lawEMG_;

    WristMode wrist_mode_ = WristMode::CEAC;
    ElbowMode elbow_mode_ = ElbowMode::CEAC;
    HandAction hand_action_ = HandAction::STOP;

    std::vector<int8_t> MaskOpen_  = {0, 0, 1, 0, 0, 0, 0, 0}; // channels 1,2,3
    std::vector<int8_t> MaskClose_ = {0, 0, 0, 0, 1, 0, 0, 0}; // channels 5,6,7

    WristMode previous_wrist_mode_ = WristMode::CEAC;
    ElbowMode previous_elbow_mode_ = ElbowMode::CEAC;

    bool global_switch_ = 0; // to switch between posture and myo with double cocontraction wrist

    static const int c_nElectrodes = 8;

    int cntImu_ = 0;
    bool b_toggleModeNext_ = false;
    bool b_isCeacActive_ = false;

public:
    enum ButtonColor {
        NONE,
        BLUE,
        WHITE,
        RED
    };

    enum HandMachineState {
        NEUTRAL,
        BIC_FIRST_CONTRACT,
        BIC_FIRST_RELEASE,
        BIC_SECOND_CONTRACT,
        BIC_SECOND_RELEASE,
        BIC_THIRD_CONTRACT,
        BIC_THIRD_RELEASE,
        BIC_HELD_CONTRACT,
        TRIC_FIRST_CONTRACT,
        TRIC_FIRST_RELEASE,
        TRIC_SECOND_CONTRACT,
        TRIC_SECOND_RELEASE,
        TRIC_THIRD_CONTRACT,
        TRIC_THIRD_RELEASE,
        TRIC_HELD_CONTRACT
    };

    // addition from Wendelin

    // Remote Control Input for EMG simulation
    Socket socket_;
    bool emg_flag_ = 0; // 0: no remote, 1: remote connected
    double addEmgFactor_ = 3;

    void addEMG();


    // variable gains for switching in lawEMG
    double gainEmgElbow3_ = 1.0;
    double gainEmgElbow5_ = 1.0;
    double gainEmgWrist4_ = 1.0;
    double gainEmgWrist6_ = 1.0;


    // EMG bic/tric state machine durations:
    int contractMinDuration = 80 / c_period;
    int contractMaxDuration = 480 / c_period; //240 / c_period;
    int releaseMinDuration = 80 / c_period;
    int releaseMaxDurationBic = 240 / c_period; //120 / c_period;
    int releaseMaxDurationTric = 240 / c_period;

};

#endif // CYBATHLON_H
