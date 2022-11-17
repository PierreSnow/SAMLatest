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

    void readAllADC();
    void changeGripPattern(TaskaHand::GRIP grip);
    void processHandMotion(int emgBiceps, int emgTriceps, int16_t wristButtonsLevel);
    void processTouch();
    void changeTouch();

    std::shared_ptr<SAM::Components> _robot;

    clock::time_point _start_time;
    int _cnt_loop;

    int _cnt_imu;
    LawIMU_wrist _lawimu;

    Param<int> _lambdaW;
    Param<double> _thresholdW;

    std::ifstream _param_file;
    static const uint16_t _n_electrodes = 6;
    int _th[_n_electrodes];
    uint16_t _electrodes[_n_electrodes];

    static const uint16_t _order_filter = 3;
    double _filter_coef[_order_filter+1];
    bool _filter = 1;

    bool _touch = 0; 

    bool _elbow = 1; //switch between elbow and wrist flexion (if no wrist flexion, deactivate elbow)

    std::ofstream _file;
};

#endif // CYBATHLON_H
