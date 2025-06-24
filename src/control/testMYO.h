#ifndef TESTMYO_H
#define TESTMYO_H

#include "sam/sam.h"
#include "components/external/myoband/myoband.h"
#include "utils/threaded_loop.h"

#include "components/internal/imu/bno055.h"

#include "components/internal/hand/rsl_hand.h"

class TestMYO : public ThreadedLoop {
public:
    explicit TestMYO(std::shared_ptr<SAM::Components> robot);
    // explicit TestMYO(std::shared_ptr<SAM::Components> robot);
    ~TestMYO() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void LowPassFilter(double cutoffFrequency, double input, double& output); // copied from "control/algo/lawvive.h"
    double exec_time_ = 0; // for low pass filter

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;

    double x_ref = 0; // reference position for wrist rotation
    double x_t = 0; // start position of wrist rotation
    double epsilonWristRot = 0;
    double deadzoneWristRot = 2; //0.02; // degree
    double wristRotVelocity_ = 0; // velocity of wrist rotation
    double cutoffFrequencyWrist_ = 0; //.1; 
    double p_prono_stab = 10;
    double p_prono_CEAC = 3;
    int k_=0;
    double euler_ref_CEAC[3];
    double euler_ref_stab[3];
    
    enum Mode {Mode_CEAC, Mode_stab};
    Mode mode_ = Mode_CEAC;
    int above_threshold_counter_mode_ = 0; // counter for emg above threshold
    int threshold_cycles_mode_ = 35; // Number of cycles above threshold to switch

    int above_threshold_counter_handclose_ = 0;
    int threshold_cycles_handclose_ = 25; // Number of cycles above threshold to switch
    int above_threshold_counter_handopen_ = 0;
    int threshold_cycles_handopen_ = 25; // Number of cycles above threshold to switch
};

#endif // TESTMYO_H
