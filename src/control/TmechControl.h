#ifndef TMECHCONTROL_H
#define TMECHCONTROL_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "components/internal/imu/bno055.h"
#include "utils/threaded_loop.h"
#include "roboclaw/roboclaw.h"

class TmechControl : public ThreadedLoop {
public:
    explicit TmechControl(std::shared_ptr<SAM::Components> robot);
    ~TmechControl() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    double invHermite(double theta_d, double xf, double tf, double tol = 1e-10);
    bool first_time;
    bool b1;
    bool b2;
    bool b3;
    bool b4;
    bool last_b4;
    bool b4_curr;
    bool motor_state;
    bool first_loop = true;
    bool first_loopV2 = true;
    double t_0;
    double x_init;

    int pot1;
    int pot2;
    bool indicator;
    bool last_b1 = false; // 上一帧b1状态
    int mode_;  
    double time_loop;
    bool indicator_trajectory;
    bool last_b2;
    double traj_start_time;
    double prev_slave = 0;
    double prev_e3 = 0;
    double prev_e1 = 0;
    double diff_est_vel = 0; // 差分估计的速度

    double h;
    double z1;
    double z2;
    double z1_plus;
    double z2_plus;
    double t_m;
    double ld1 = 2.5;
    double ld2 = 2.5*2.5;
    double k1 = 10;
    double k2 = 400;
    double tau = 5; 
    double delta_z1 = 0;
    double delta_z2 = 0;
    double delta_z3 = 0;
    double z3 = 0;
    double alpha = 0;  
    double diff_e1 = 0;
    double ym = 0;
    double y_side = 0;
    double yf_1 = 0;
    double yf_2 = 0;
    double yf_3 = 0;
    double yf_4 = 0;
    double ym_side = 0;
    double ym_1 = 0;
    double ym_2 = 0;
    double ym_3 = 0;
    double ym_4 = 0;
    double yf = 0;
    double abs_yf = 0;

    std::ofstream outputFile_;  // 用于记录数据到文件
    RC::RoboClaw roboclaw;
    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;
    std::chrono::time_point<std::chrono::steady_clock> case2_enter_time_;

    clock::time_point startTime_;
};

#endif // TESTBNO_H