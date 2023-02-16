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
    static const int c_nElectrodes = 6;
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 3;
    static std::array<uint16_t, c_nElectrodes> s_emgTh;
    static std::array<double, c_filterOrder + 1> s_filterCoef;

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
    static std::array<TaskaHand::GRIP, 4> s_gripGlobalSet;
    // Color map to indicate which grip pattern is active
    static std::map<TaskaHand::GRIP, LedStrip::color> s_gripColorMap;
    // Task-specific grip profiles, available with wrist buttons
    static std::array<TaskaHand::GRIP, 2> s_gripProfileBottleCrate;
    static std::array<TaskaHand::GRIP, 2>  s_gripProfileCupStacking;
    static std::array<TaskaHand::GRIP, 2>  s_gripProfileCleanSweep;

    void readAllADC();
    void changeGripPattern(TaskaHand::GRIP grip);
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
