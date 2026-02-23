#ifndef CYBATHLON_H
#define CYBATHLON_H

#include "sam/sam.h"
#include "control/algo/lawimu2dof.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <vector>
#include <map>

class Cybathlon : public ThreadedLoop, public MqttUser {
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
                      {"oppos", {TaskaHand::GRIP::OPPOSITION, LedStrip::green, 9, 0, false} },    // Kitchen
                      {"thumb", {TaskaHand::GRIP::CUSTOM5, LedStrip::purple, 1, 5, false} },      // Dishes
                      {"pincer", {TaskaHand::GRIP::CLOSEPINCER, LedStrip::blue, 9, 0, false} },   // Laundry
                      {"wireMyo", {TaskaHand::GRIP::CUSTOM3, LedStrip::yellow, 9, 0, false} },    // Wire
                      {"wireCcc", {TaskaHand::GRIP::CUSTOM3, LedStrip::white, 9, 0, true} },
                      {"gobelet", {TaskaHand::GRIP::CUSTOM1, LedStrip::cyan, 9, 0, false} },      // Cup stacking
                      {"sweep", {TaskaHand::GRIP::CUSTOM2, LedStrip::orange, 1, 0, false} } };    // Clean Sweep

    // Parameters for EMG acquisition
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, SAM::Sensors::c_nElectrodes>
        c_emgTh = { 5000, 4000, 3000, 2500, 1700, 2500, 3000, 3000 };

    static inline const std::array<double, c_filterOrder + 1>
        c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };

    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    static const bool c_useLedMatrix = false;

    explicit Cybathlon(std::shared_ptr<SAM::Components> robot);
    ~Cybathlon() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static const int c_period = 40;  // [ms]

    // Strategy-specific grip sequences
    // User goes through them with wrist buttons or double contractions
    static inline const std::vector<std::string>
        c_gripSeqFast = { "bottle", "oppos", "bottle",  // Bottles
                          "oppos",                      // Kitchen
                          "thumb",                      // Dishes
                          "wireMyo", "wireCcc",         // Wire
                          "gobelet", "oppos",           // Cup stacking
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
    void getQuat();
    void tareImu();
    void initIMU();

    // CAPACITIVE SENSORS [deprecated 09/2022]
    void processTouch();

    clock::time_point startTime_;
    std::ofstream file_;

    std::shared_ptr<SAM::Components> robot_;
    std::vector<LedStrip::color> braceletColors_;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    uint16_t prevEmgBicTric_[2];
    // The activation string stores the indices (as digit characters) of all
    // currently active muscle sites, according to EMG thresholds and margins.
    // N.B. muscle sites can be active even if corresponding joints are not moving
    std::string activationStr_;

    bool b_elbowPriority_ = true;
    SAM::Joints::State elbowState_ = SAM::Joints::STOP,
                       pronosupState_ = SAM::Joints::STOP,
                       handState_ = SAM::Joints::STOP;

    bool b_heldContractShortcut_ = true;
    double shortcutGain_ = 0.4;

    std::vector<std::string> gripSeq_ = c_gripSeqFast;  // Currently active grip sequence
    unsigned int gripSeqIndex_;                         // Index of current grip pattern [0-9]
    TaskaHand::GRIP currentGrip_;
    int gripSpeedBase_, gripSpeedAdd_;

    bool b_isWristCccActive_ = false,
         b_toggleCccNext_ = false;
    Eigen::Quaterniond quatForearm_;
    LawImu2Dof lawImu_;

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
        TRIC_HELD_CONTRACT,
        CO_FIRST_CONTRACT,
        CO_FIRST_RELEASE,
        CO_SECOND_CONTRACT,
        CO_SECOND_RELEASE,
        CO_HELD_CONTRACT
    };
};

#endif // CYBATHLON_H
