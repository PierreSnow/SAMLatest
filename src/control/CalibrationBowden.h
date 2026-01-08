#ifndef CALIBRATION_BOWDEN_H
#define CALIBRATION_BOWDEN_H

#include "sam/sam.h"
#include "components/internal/imu/bno055.h"
#include "utils/threaded_loop.h"
#include "algo/lawimu2dof.h"
#include "roboclaw/roboclaw.h"

class CharacBowden : public ThreadedLoop, LawImu2Dof {
public:
    explicit CharacBowden(std::shared_ptr<SAM::Components> robot);
    ~CharacBowden() override;
private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    std::shared_ptr<SAM::Components> robot_;
    std::ofstream outputFile_;  // 用于记录数据到文件
    clock::time_point startTime_;
    double ei;
    RC::RoboClaw roboclaw;
    double theta;
    double h = 0.005;
    double z1 = 0;
    double z2 = 360*2*3.14*2*0.005*0;
    double z1_plus;
    double z2_plus; 

    //const double a0 =  2.0;
    //const double a1 = -1.9695651140202404;
    //const double b1 = -0.93764306178331;

    // 30 deg phase 
    //const double a0 =  1.398846959200413;
    //const double a1 = -1.3681137528550487;
    //const double b1 = -0.9565366827711749;

    // 10 deg phase lag
    const double a0 =  1.206;
    const double a1 = -1.174;
    const double b1 = -0.963;

    //const double a0 =  1.437;
    //const double a1 = -1.405;
    //const double b1 = -0.956;

    //const double a0 =  1.5;
    //const double a1 = -1.469317746325599;
    //const double b1 = -0.9533565469443985;

    // phase = 30 deg 
    //const double a0 =  1.731;
    //const double a1 = -1.7;
    //const double b1 = -0.947;    

    double prev_v_a =0;
    //const double a0 =  2.126;
    //const double a1 = -2.095;
    //const double b1 = -0.9384;  

    //const double a0 =  1.411;
    //const double a1 = -1.38;
    //const double b1 = -0.95;  

    //const double a0 =  1.3800;
    //const double a1 = -1.3492;
    //const double b1 = -0.9570;


    // ---- states (keep them between iterations) ----
    double omega_ref_prev = 0.0;
    double omega_cmd_prev = 0.0;

    double diff_est_vel = 0.0;
};

#endif // CHARACBOWDEN_H