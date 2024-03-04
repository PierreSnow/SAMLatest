#ifndef CYBFEEDBACK_H
#define CYBFEEDBACK_H

#include "sam/sam.h"
#include "control/algo/lawimu_wrist.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <map>

class CybFeedback : public ThreadedLoop, public MqttUser {
public:
    explicit CybFeedback(std::shared_ptr<SAM::Components> robot);
    ~CybFeedback() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static inline const struct LedStrip::color c_FlexPronatColor = LedStrip::blue, c_ExtSupinColor = LedStrip::red;

    // Parameters for EMG acquisition
    static const int c_nElectrodes = 6;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, c_nElectrodes>
    c_emgTh = { 5000, 5000, 3000, 1700, 2500, 2500 };
    static inline const std::array<double, c_filterOrder + 1>
    c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };
    static inline const std::array<int, c_nElectrodes>
    c_channelSwap = {0, 1, 2, 4, 3, 5};

    void readAllADC();
    std::string fillGauge(int iEmg);
    void updateLed(LedStrip::color elbowColor, LedStrip::color wristColor);

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;

    uint16_t emgValues_[c_nElectrodes];

    std::ifstream paramFile_;
    std::ofstream file_;
};

#endif // CYBFEEDBACK_H
