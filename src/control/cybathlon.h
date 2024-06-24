#ifndef CYBATHLON_H
#define CYBATHLON_H

#include "sam/sam.h"
#include "control/algo/lawimu_wrist.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <vector>
#include <map>

class Cybathlon : public ThreadedLoop, public MqttUser {
public:
    enum ButtonColor {
        NONE,
        BLUE,
        WHITE,
        RED
    };

    struct GripSetting {
        LedStrip::color col;
        bool moveFast;
    };

    // Parameters for EMG acquisition
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, SAM::Sensors::c_nElectrodes>
        c_emgTh = { 5000, 5000, 3000, 2500, 1700, 2500, 2500, 2500 };

    static inline const std::array<double, c_filterOrder + 1>
        c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };

    explicit Cybathlon(std::shared_ptr<SAM::Components> robot);
    ~Cybathlon() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void initIMU();

private:
    static const bool c_useLedMatrix = false;
    static const int c_period = 40;  // [ms]
    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    // Settings map attributing a color and speed to each relevant grip pattern
    static inline const std::map<TaskaHand::GRIP, GripSetting>
        c_gripSettingsMap = { {TaskaHand::GRIP::GRIP_OPPOSITION, {LedStrip::green, true} },
                              {TaskaHand::GRIP::GRIP_CLOSEPINCER, {LedStrip::blue, false} },
                              {TaskaHand::GRIP::GRIP_CUSTOM1, {LedStrip::cyan, false} },
                              {TaskaHand::GRIP::GRIP_CUSTOM2, {LedStrip::orange, false} },
                              {TaskaHand::GRIP::GRIP_CUSTOM3, {LedStrip::yellow, true} },
                              {TaskaHand::GRIP::GRIP_CUSTOM4, {LedStrip::red, true} },
                              {TaskaHand::GRIP::GRIP_CUSTOM5, {LedStrip::purple, false} } };

    // Strategy-specific grip sequences
    // User goes through them with wrist buttons or double contractions
    static inline const std::vector<TaskaHand::GRIP>
        c_gripSeqFast = { TaskaHand::GRIP::GRIP_CUSTOM4,     // Bottles
                          TaskaHand::GRIP::GRIP_OPPOSITION,
                          TaskaHand::GRIP::GRIP_CUSTOM4,
                          TaskaHand::GRIP::GRIP_OPPOSITION,  // Kitchen
                          TaskaHand::GRIP::GRIP_CUSTOM5,     // Dishes
                          TaskaHand::GRIP::GRIP_CUSTOM3,     // Wire
                          TaskaHand::GRIP::GRIP_CUSTOM1,     // Gobelet
                          TaskaHand::GRIP::GRIP_OPPOSITION,
                          TaskaHand::GRIP::GRIP_CUSTOM2      // Clean sweep
                        };
    static inline const std::vector<TaskaHand::GRIP>
        c_gripSeqShow = { TaskaHand::GRIP::GRIP_OPPOSITION,   // Kitchen
                          TaskaHand::GRIP::GRIP_CUSTOM5,      // Dishes
                          TaskaHand::GRIP::GRIP_CLOSEPINCER,  // Laundry
                          TaskaHand::GRIP::GRIP_CUSTOM5,
                          TaskaHand::GRIP::GRIP_CUSTOM3,      // Wire
                          TaskaHand::GRIP::GRIP_CUSTOM1,      // Gobelet
                          TaskaHand::GRIP::GRIP_OPPOSITION,
                          TaskaHand::GRIP::GRIP_CUSTOM2       // Clean sweep
                        };

    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void changeGripPattern(TaskaHand::GRIP grip);
    void updateGripSettings(TaskaHand::GRIP grip);
    void updateLeds(std::vector<uint32_t> levels = {});
    void setWristParams(std::string args, bool setGains);
    void processTouch();
    void changeTouch();

    clock::time_point startTime_;
    std::ofstream file_;

    std::shared_ptr<SAM::Components> robot_;
    LedStrip::color braceletColor_;

    bool b_moveHandFast_ = false;

    LawIMU_wrist lawImu_;
    int cntImu_;
    int gainPronat_ = 4, gainSupin_ = 4;
    double threshPronat_ = 3., threshSupin_ = 3.;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    bool b_elbowPriority_ = true;

    bool b_useTouchSensor_ = false;
};

#endif // CYBATHLON_H
