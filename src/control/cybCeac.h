#ifndef CYBCEAC_H
#define CYBCEAC_H

#include "sam/sam.h"
#include "control/cybathlon.h"
#include "control/algo/lawimu2dof.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <vector>
#include <map>

class CybCeac : public ThreadedLoop, public MqttUser {
public:
    explicit CybCeac(std::shared_ptr<SAM::Components> robot);
    ~CybCeac() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    enum CompensatoryDof {
        TrunkForwardBend,
        TrunkLateralBend,
        ShoulderAbduction,
    };

    static constexpr double c_period = 40.;  // [ms]
    static constexpr double c_velPronoSupGain = 1.27;

    // Strategy-specific grip sequences
    // User goes through them with wrist buttons or double contractions
    static inline const std::vector<std::string>
        c_gripSeq = { "oppos", "bottle",  // Bottles
                      "thumb",            // Dishes
                      "pincer",
                      "wireMyo",          // Wire
                      "sweep"             // Clean sweep
                      "gobelet" };        // Cup stacking

    void processElbowMotion(uint16_t emgFlex, uint16_t emgExt);
    void processWristMotion(uint16_t emgPronat, uint16_t emgSupin);
    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);
    void changeGripPattern(std::string gripCode);
    void getQuat(bool fromTrunk);
    void tareBothImu();
    void initForearmImu();
    void setAlpha(std::string val, CompensatoryDof dof);

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;
    std::vector<LedStrip::color> braceletColors_;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];

    bool b_elbowPriority_ = true,
         b_isWristLocked_ = false;
    SAM::Joints::State elbowState_ = SAM::Joints::STOP,
                       pronosupState_ = SAM::Joints::STOP,
                       handState_ = SAM::Joints::STOP;

    std::vector<std::string> gripSeq_ = c_gripSeq;  // Currently active grip sequence
    unsigned int gripSeqIndex_;                     // Index of current grip pattern [0-9]
    TaskaHand::GRIP currentGrip_;
    int gripSpeedBase_, gripSpeedAdd_;

    bool b_isCeacActive_ = false,
         b_toggleCeacNext_ = false;
    Eigen::Quaterniond quatTrunk_;    // From external NGIMU
    Eigen::Quaterniond quatForearm_;  // From internal NGIMU
    LawImu2Dof lawTrunkForward_,
               lawTrunkLateral_,
               lawForearm_;
    double alphaTrunkForward_,
           alphaTrunkLateral_,
           alphaForearm_;
};

#endif // CYBCEAC_H
