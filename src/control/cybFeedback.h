#ifndef CYBFEEDBACK_H
#define CYBFEEDBACK_H

#include "sam/sam.h"
#include "control/algo/lawimu_wrist.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <random>

class CybFeedback : public ThreadedLoop, public MqttUser {
public:
    explicit CybFeedback(std::shared_ptr<SAM::Components> robot);
    ~CybFeedback() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static const int c_period = 40;  // [ms]
    static inline const struct LedStrip::color
        c_FlexPronatColor = LedStrip::blue,
        c_ExtSupinColor = LedStrip::red;

    // Parameters for EMG acquisition
    static const int c_nElectrodes = 6;
    static const int c_filterOrder = 3;
    static inline const std::array<uint16_t, c_nElectrodes>  // 5000, 5000, 3000, 2500, 1700, 2500
        c_emgTh = { 5000, 5000, 2500, 2500, 3000, 1700 };
    static inline const std::array<double, c_filterOrder + 1>
        c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };
    static inline const std::array<int, c_nElectrodes>
        c_channelSwap = {0, 1, 3, 5, 2, 4};

    void readSixEmg();
    std::string fillGauge(int iEmg);               // Print horizontal 10-level gauge in terminal
    std::string getInstruction(std::string code);  // Get string expressing single-site or dual-site instruction
    void updateLed(LedStrip::color elbowColor,     // Color-coded visual feedback of elbow and wrist commands
                   LedStrip::color wristColor);
    std::vector<std::string> shuffleSequence();    // Get random sequence where EMG sites are not repeated
                                                   // between successive instructions
    bool checkSuccessiveCodes(std::string code1, std::string code2);

    clock::time_point startTime_;
    int loopCnt_;

    std::shared_ptr<SAM::Components> robot_;

    uint16_t emgValues_[c_nElectrodes];

    // Sequence of instructions, as a vector of strings
    // Each instruction is coded as a one- or two-digit number indicating site(s) to contract
    std::vector<std::string> instructSequence_;
    // Random number generator
    std::mt19937 randNumGen_;
    // Logfile where EMG values and instructions are recorded
    std::ofstream file_;
};

#endif // CYBFEEDBACK_H
