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
    enum ActuatorState {
        STOP = 0,
        SUPIN_FLEX_OPEN = 1,
        PRONAT_EXTEND_CLOSE = -1
    };

    // Parameters for EMG acquisition
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, SAM::Sensors::c_nElectrodes>
        c_emgTh = { 5000, 4000, 3000, 2500, 1700, 2500, 3000, 3000 };

    static inline const std::array<double, c_filterOrder + 1>
        c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };

    explicit Cybathlon(std::shared_ptr<SAM::Components> robot);
    ~Cybathlon() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void initIMU();

private:
    struct GripSetting {
        TaskaHand::GRIP grip;
        LedStrip::color col;
        int moveSpeedBase;
        int moveSpeedAdd;
        bool isCccActive;
    };

    static const bool c_useLedMatrix = true;
    static const int c_period = 40;  // [ms]
    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    // Settings map attributing a color and speed to each relevant grip pattern
    static inline const std::map<std::string, GripSetting>
        c_gripMap = { {"bottle", {TaskaHand::GRIP::CUSTOM4, LedStrip::red, 9, 0, false} },        // Bottles
                      {"oppos", {TaskaHand::GRIP::OPPOSITION, LedStrip::green, 1, 5, false} },    // Kitchen
                      {"thumb", {TaskaHand::GRIP::CUSTOM5, LedStrip::purple, 1, 5, false} },      // Dishes
                      {"pincer", {TaskaHand::GRIP::CLOSEPINCER, LedStrip::blue, 9, 0, false} },   // Laundry
                      {"wireMyo", {TaskaHand::GRIP::CUSTOM3, LedStrip::yellow, 9, 0, false} },    // Wire
                      {"wireCcc", {TaskaHand::GRIP::CUSTOM3, LedStrip::white, 9, 0, true} },
                      {"gobelet", {TaskaHand::GRIP::CUSTOM1, LedStrip::cyan, 9, 0, false} },      // Cup stacking
                      {"sweep", {TaskaHand::GRIP::CUSTOM2, LedStrip::orange, 1, 0, false} } };    // Clean Sweep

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
        c_gripSeqShow = { "pincer",
                          "thumb" };

    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void changeGripPattern(std::string gripCode);
    void setWristParams(std::string args, bool setGains);
    void updateLeds(std::vector<uint32_t> levels = {});
    void getQuat();
    void tareImu();

    // CAPACITIVE SENSORS [deprecated 09/2022]
    void processTouch();

    clock::time_point startTime_;
    std::ofstream file_;

    std::shared_ptr<SAM::Components> robot_;



    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    std::string activationStr_;

    double elbowVel_ = 32.;

    std::vector<std::string> gripSeq_ = c_gripSeqFast;  // Currently active grip sequence
    unsigned int gripSeqIndex_;                         // Index of current grip pattern [0-9]
    TaskaHand::GRIP currentGrip_;
    std::vector<LedStrip::color> braceletColors_;
    int gripSpeedBase_, gripSpeedAdd_;

    bool b_isWristCccActive_ = false,
         b_toggleCccNext_ = false;
    Eigen::Quaterniond quatForearm_;
    LawImu2Dof lawImu_;
    double gainPronat_ = 4., gainSupin_ = 4.,
           threshPronat_ = 3., threshSupin_ = 3.,  // [°]
           lowPassAlpha_ = 0.;

    bool b_useExtImu_,
         b_useTwoDofWrist_ = false,
         b_useWristFlex_ = false,
         b_elbowPriority_ = true;

    ActuatorState elbowState_ = STOP,
                  pronosupState_ = STOP,
                  flexorState_ = STOP,
                  handState_ = STOP;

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
};

#endif // CYBATHLON_H
