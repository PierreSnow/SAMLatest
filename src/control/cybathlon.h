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
    explicit Cybathlon(std::shared_ptr<SAM::Components> robot);
    ~Cybathlon() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void initIMU();

private:
    // Global set of four grips, available with double contractions
    static std::array<TaskaHand::GRIP, 4> s_gripGlobalSet;
    // Color map to indicate which grip pattern is active
    static std::map<TaskaHand::GRIP, LedStrip::color> s_gripColorMap;
    // Task-specific grip profiles, available with wrist buttons
    static std::array<TaskaHand::GRIP, 2> s_gripProfileBottleCrate;
    static std::array<TaskaHand::GRIP, 2>  s_gripProfileCupStacking;
    static std::array<TaskaHand::GRIP, 2>  s_gripProfileCleanSweep;

    // Parameters for EMG acquisition
    static const uint16_t s_nElectrodes = 6;
    static const uint16_t s_filterOrder = 3;

    void readAllADC();
    void changeGripPattern(TaskaHand::GRIP grip);
    void processHandMotion(int emgBiceps, int emgTriceps, int16_t wristButtonsLevel);
    void processTouch();
    void changeTouch();

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;

    LawIMU_wrist lawImu_;
    int cntImu_;
    Param<int> lambdaW_;
    Param<double> thresholdW_;

    uint16_t emgValues_[s_nElectrodes];
    int emgTh_[s_nElectrodes];
    double filterCoef_[s_filterOrder + 1];
    bool applyEmgFilter_ = true;

    std::ifstream paramFile_;
    std::ofstream file_;

    bool useTouchSensor_ = false;
};

#endif // CYBATHLON_H
