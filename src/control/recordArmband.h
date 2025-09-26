#ifndef RECORDARMBAND_H
#define RECORDARMBAND_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>

class RecordArmband : public ThreadedLoop, public MqttUser {
public:
    explicit RecordArmband(std::shared_ptr<SAM::Components> robot);
    ~RecordArmband() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static constexpr double c_period = 20.;  // [ms]

    static inline const std::string c_logfileBase = "recArm_",
                                    c_seqFile = "Single";

    static const int c_nElectrodes = 4;
    static inline const std::array<int, c_nElectrodes>
        c_emgTh = {4000, 4000, 4000, 4000};
    static inline const std::array<std::string, c_nElectrodes + 1>
        c_instructArr = {"Fermer main (rouge)", "Ouvrir main (vert)",
                         "Allumer violet (triceps latéral)", "Allumer jaune (biceps latéral)",
                         "Repos"};

    void startSeq(int ind);
    void readEmgChannels();

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;
    std::array<int, c_nElectrodes> emgValues_;

    // Sequence of instructions, as a vector of strings
    // Each instruction is coded as a one- or two-digit number indicating site(s) to contract
    std::vector<std::string> instructSeq_;
    int seqIndex_;
    std::string logPrefix_;

    // Logfile where EMG values and instructions are recorded
    std::ofstream file_;
};

#endif // RECORDARMBAND_H
