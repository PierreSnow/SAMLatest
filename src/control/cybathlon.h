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
    // Parameters for EMG acquisition
    static const int c_nElectrodes = 8;
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, c_nElectrodes>
    c_emgTh = { 4000, 4000, 3000, 2500, 1700, 2500, 1500, 1500 };
    static inline const std::array<double, c_filterOrder + 1>
    c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };

    explicit Cybathlon(std::shared_ptr<SAM::Components> robot);
    ~Cybathlon() override;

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
    c_gripGlobalSet = { TaskaHand::GRIP::GRIP_CUSTOM1,     // "Gobelet": Manipulate cups accurately
                        TaskaHand::GRIP::GRIP_OPPOSITION,  // Stack cups firmly
                        TaskaHand::GRIP::GRIP_CUSTOM4,     // "TriAlt": Grab bottle by the neck
                        TaskaHand::GRIP::GRIP_CUSTOM2};    // "PincAlt": Grasp tiny objects

    // Color map to indicate which grip pattern is active
    static inline const std::map<TaskaHand::GRIP, LedStrip::color>
    c_gripColorMap = { {c_gripGlobalSet[0], LedStrip::yellow},
                       {c_gripGlobalSet[1], LedStrip::green},
                       {c_gripGlobalSet[2], LedStrip::red},
                       {c_gripGlobalSet[3], LedStrip::blue} };

    // Task-specific grip profiles, available with wrist buttons
    static inline const std::array<TaskaHand::GRIP, 2>
        c_gripProfileBottleCrate = { c_gripGlobalSet[2], c_gripGlobalSet[1] },             // Red
        c_gripProfileCupStacking = { c_gripGlobalSet[0], c_gripGlobalSet[1] },             // White
        c_gripProfileCleanSweep =  { TaskaHand::GRIP::GRIP_CUSTOM3, c_gripGlobalSet[3] };  // Blue
                                                   // "FilDeFer": Grasp handle of loop tool
    void readAllADC();
    void changeGripPattern(TaskaHand::GRIP grip);
    void updateColorCode(TaskaHand::GRIP grip);
    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void processTouch();
    void changeTouch();

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;

    LawIMU_wrist lawImu_;
    int cntImu_;
    Param<int> lambdaW_;
    Param<double> thresholdW_;

    uint16_t emgValues_[c_nElectrodes];

    std::ifstream paramFile_;
    std::ofstream file_;

    bool useTouchSensor_ = false;
};

#endif // CYBATHLON_H
