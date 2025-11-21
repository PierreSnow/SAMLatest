#ifndef ITERATIVECONTROL_H
#define ITERATIVECONTROL_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "components/internal/imu/bno055.h"
#include "utils/threaded_loop.h"
#include "roboclaw/roboclaw.h"

class IterativeControl : public ThreadedLoop {
public:
    explicit IterativeControl(std::shared_ptr<SAM::Components> robot);
    ~IterativeControl() override;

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

    double coeff = 0.05;
    double prev_current_a = 0;
    
    std::ofstream outputFile_;  // 用于记录数据到文件
    RC::RoboClaw roboclaw;
    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;
    std::chrono::time_point<std::chrono::steady_clock> case2_enter_time_;

    clock::time_point startTime_;
};

#endif // TESTBNO_H