#ifndef CYB39_H
#define CYB39_H

#include "sam/sam.h"
#include "control/algo/lawimu2dof.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>

class Cyb39 : public ThreadedLoop, public MqttUser {
public:
    explicit Cyb39(std::shared_ptr<SAM::Components> robot);
    ~Cyb39() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    enum ElbowMode {  // Elbow behavior in absence of EMG activation
        MAINTAIN,  // Motor maintains joint at latest position
        DROP,      // Motor lets joint slowly drop down due to gravity
        TORQUE     // Motor performs torque control proportional to EMG
    };

    static const int c_period = 40;  // [ms]
    //static constexpr
    double c_torqueGain = 0.2,   // @SM TEST
                            c_dropTorque = 250.;  // [mA]

    void processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps);
    void getQuat();
    void tareImu();

    clock::time_point startTime_;
    std::ofstream file_;

    std::shared_ptr<SAM::Components> robot_;

    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    std::string activationStr_;

    bool b_isWristCccActive_ = false,
         b_toggleCccNext_ = false;
    Eigen::Quaterniond quatForearm_;
    LawImu2Dof lawImu_;
    double gainPronat_   = 4., gainSupin_   = 4., gainFlexExt_   = 3.,
           threshPronat_ = 3., threshSupin_ = 3., threshFlexExt_ = 3.;  // [°]

    TaskaHand::GRIP currentGrip_;
    ElbowMode elbowMode_ = MAINTAIN;
    SAM::Joints::State elbowState_ = SAM::Joints::STOP,
                       pronosupState_ = SAM::Joints::STOP,
                       flexorState_ = SAM::Joints::STOP,
                       handState_;
    bool b_useWristFlex_ = true,
         b_useElbow_ = true,
         b_elbowPriority_ = true;

    enum HandMachineState {
        NEUTRAL,
        BIC_FIRST_CONTRACT,
        BIC_FIRST_RELEASE,
        BIC_SECOND_CONTRACT,
        BIC_SECOND_RELEASE,
        BIC_THIRD_CONTRACT,
        BIC_THIRD_RELEASE,
        BIC_HELD_CONTRACT,
        TRIC_FIRST_CONTRACT,
        TRIC_FIRST_RELEASE,
        TRIC_SECOND_CONTRACT,
        TRIC_SECOND_RELEASE,
        TRIC_THIRD_CONTRACT,
        TRIC_THIRD_RELEASE,
        TRIC_HELD_CONTRACT
    };
};

#endif // CYB39_H
