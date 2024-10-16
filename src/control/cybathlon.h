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
    // Parameters for EMG acquisition
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, SAM::Sensors::c_nElectrodes>
        c_emgTh = { 5000, 4000, 3000, 2500, 1700, 2500, 2500, 2500 };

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
        LedStrip::color col;
        int moveSpeedBase;
        int moveSpeedAdd;
    };

    static const bool c_useLedMatrix = false;
    static const int c_period = 40;  // [ms]
    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    // Settings map attributing a color and speed to each relevant grip pattern
    static inline const std::map<TaskaHand::GRIP, GripSetting>
        c_gripSettingsMap = { {TaskaHand::GRIP::OPPOSITION, {LedStrip::green, 1, 5} },
                              {TaskaHand::GRIP::CLOSEPINCER, {LedStrip::blue, 9, 0} },
                              {TaskaHand::GRIP::CUSTOM1, {LedStrip::cyan, 9, 0} },
                              {TaskaHand::GRIP::CUSTOM2, {LedStrip::orange, 1, 0} },
                              {TaskaHand::GRIP::CUSTOM3, {LedStrip::yellow, 9, 0} },
                              {TaskaHand::GRIP::CUSTOM4, {LedStrip::red, 9, 0} },
                              {TaskaHand::GRIP::CUSTOM5, {LedStrip::purple, 1, 5} } };

    // Strategy-specific grip sequences
    // User goes through them with wrist buttons or double contractions
    static inline const std::vector<TaskaHand::GRIP>
        c_gripSeqFast = { TaskaHand::GRIP::CUSTOM4,     // Bottles
                          TaskaHand::GRIP::OPPOSITION,
                          TaskaHand::GRIP::CUSTOM4,
                          TaskaHand::GRIP::OPPOSITION,  // Kitchen
                          TaskaHand::GRIP::CUSTOM5,     // Dishes
                          TaskaHand::GRIP::CUSTOM3,     // Wire
                          TaskaHand::GRIP::CUSTOM1,     // Gobelet
                          TaskaHand::GRIP::OPPOSITION,
                          TaskaHand::GRIP::CUSTOM2      // Clean sweep
                        };
    static inline const std::vector<TaskaHand::GRIP>
        c_gripSeqShow = { TaskaHand::GRIP::OPPOSITION,   // Kitchen
                          TaskaHand::GRIP::CUSTOM5,      // Dishes
                          TaskaHand::GRIP::CLOSEPINCER,  // Laundry
                          TaskaHand::GRIP::CUSTOM5,
                          TaskaHand::GRIP::CUSTOM3,      // Wire
                          TaskaHand::GRIP::CUSTOM1,      // Gobelet
                          TaskaHand::GRIP::OPPOSITION,
                          TaskaHand::GRIP::CUSTOM2       // Clean sweep
                        };

    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void changeGripPattern(TaskaHand::GRIP grip);
    void updateGripSettings(TaskaHand::GRIP grip);
    void updateLeds(std::vector<uint32_t> levels = {});
    void getQuat();
    void tareImu();
    void setWristParams(std::string args, bool setGains);

    void processTouch();
    void changeTouch();

    clock::time_point startTime_;
    std::ofstream file_;

    std::shared_ptr<SAM::Components> robot_;

    std::vector<TaskaHand::GRIP> gripSeq_ = c_gripSeqFast;  // Currently active grip sequence
    unsigned int gripSeqIndex_;                             // Index of current grip pattern (0-9)
    std::vector<LedStrip::color> braceletColors_;

    int gripSpeedBase_, gripSpeedAdd_;

    bool b_toggleCccNext_, b_isWristCccActive_ = false;
    Eigen::Quaterniond quatForearm_;
    LawImu2Dof lawImu_;
    double gainPronat_ = 4., gainSupin_ = 4.;
    double threshPronat_ = 3., threshSupin_ = 3.;  // [°]
    double lowPassAlpha_ = 0.;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    bool b_elbowPriority_ = true;

    bool b_useExtImu_;
    bool b_useTwoDofWrist_ = false;
    bool b_useWristFlex_ = false;
    bool b_useTouchSensor_ = false;

    enum ButtonColor {
        NONE,
        BLUE,
        WHITE,
        RED
    };

    enum ActuatorState {
        STOP,
        SUPIN_OR_FLEX,
        PRONAT_OR_EXTEND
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
