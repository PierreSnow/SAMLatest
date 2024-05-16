#ifndef CYBATHLON_H
#define CYBATHLON_H

#include "sam/sam.h"
#include "control/algo/lawimu_wrist.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <map>

class Cybathlon : public ThreadedLoop, public MqttUser {
public:
    enum ButtonColor {
        NONE,
        BLUE,
        WHITE,
        RED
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
    static const int c_period = 40;  // [ms]
    // With 6V motor, fastest feed-forward command (127) results in rotation speed
    // of about 100°/s, so conversion factor is roughly 127 / 100 = 1.27
    static constexpr double c_velPronoSupGain = 1.27;

    // Global set of four grips, available with double contractions
    static inline const std::array<TaskaHand::GRIP, 4>
        c_gripGlobalSet = { TaskaHand::GRIP::GRIP_OPPOSITION,     // Stack cups, grab door handle, carry pan
                            TaskaHand::GRIP::GRIP_CUSTOM1,        // Gobelelet: grab cups
                            TaskaHand::GRIP::GRIP_CUSTOM5,        // Clothes: grab clothespin
                            TaskaHand::GRIP::GRIP_CLOSEPINCER };  // Place clothespin in box

    // Color map to indicate which grip pattern is active 
    static inline const std::map<TaskaHand::GRIP, LedStrip::color>
        c_gripColorMap = { {c_gripGlobalSet[0], LedStrip::green},
                           {c_gripGlobalSet[1], LedStrip::yellow},
                           {c_gripGlobalSet[2], LedStrip::purple},
                           {c_gripGlobalSet[3], LedStrip::blue} };

    // Task-specific grip profiles, available with wrist buttons
    static inline const std::array<TaskaHand::GRIP, 2>
        c_gripProfileBottle = { TaskaHand::GRIP::GRIP_CUSTOM4, c_gripGlobalSet[0] },             // Red
        c_gripProfileCup =    { TaskaHand::GRIP::GRIP_CUSTOM1, c_gripGlobalSet[0] },             // White
        c_gripProfileSweep =  { TaskaHand::GRIP::GRIP_CUSTOM2, TaskaHand::GRIP::GRIP_CUSTOM3 };  // Blue

    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void changeGripPattern(TaskaHand::GRIP grip);
    void updateGripColor(TaskaHand::GRIP grip);
    void updateLeds(std::vector<uint32_t> levels = {});
    void setWristParams(std::string args, bool setGains);
    void processTouch();
    void changeTouch();

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;
    LedStrip::color braceletColor_;

    LawIMU_wrist lawImu_;
    int cntImu_;
    int gainPronat_ = 4, gainSupin_ = 4;
    double threshPronat_ = 3., threshSupin_ = 3.;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    bool b_elbowPriority_ = true;

    std::ofstream file_;

    bool useTouchSensor_ = false;
};

#endif // CYBATHLON_H
