#ifndef CYBFEEDBACK_H
#define CYBFEEDBACK_H

#include "sam/sam.h"
#include "control/cybathlon.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>

class CybFeedback : public ThreadedLoop, public MqttUser {
public:
    static std::string getInstruction(std::string code);

    explicit CybFeedback(std::shared_ptr<SAM::Components> robot);
    ~CybFeedback() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static const bool c_useLedMatrix = true;
    static const int c_period = 40;  // [ms]

    static inline const std::string c_logfileBase = "rec_";

    static inline const std::array<std::string, SAM::Sensors::c_nElectrodes + 1>
        c_instructArr = {"Fermer main (rouge)", "Ouvrir main (vert)",
                         "Fléchir coude", "Gauche poignet",
                         "Étendre coude", "Droite poignet",
                         "Allumer violet (triceps latéral)", "Allumer jaune (biceps latéral)",
                         "Repos"};

    static inline const std::array<std::string, 4>
        c_filenameArr = {"seqSingle",
                         "seqComb",
                         "seqUASingle",
                         "seqUAPairs"};

    void startSeq(int ind);
    void abortSeq();

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;
    Cybathlon::ActuatorState elbowState_ = Cybathlon::STOP,
                             pronosupState_ = Cybathlon::STOP,
                             flexorState_ = Cybathlon::STOP,
                             handState_ = Cybathlon::STOP;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    bool b_elbowPriority_ = true,
         b_useElbow_ = false,
         b_useOneDofWrist_ = false,
         b_useTwoDofWrist_ = false,
         b_useHand_ = false;

    // Sequence of instructions, as a vector of strings
    // Each instruction is coded as a one- or two-digit number indicating site(s) to contract
    std::vector<std::string> instructSeq_;
    int seqIndex_;
    std::string logPrefix_;

    // Logfile where EMG values and instructions are recorded
    std::ofstream file_;
};

#endif // CYBFEEDBACK_H
