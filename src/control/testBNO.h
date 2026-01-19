#ifndef TESTBNO_H
#define TESTBNO_H

#include "sam/sam.h"
#include "components/internal/imu/bno055.h"
#include "utils/threaded_loop.h"
#include <components/internal/gpio/gpio.h>
#include "control/algo/lawimu2dof.h"
//#include "components/internal/adc/adafruit_ads1115.h" 

class TestBNO : public ThreadedLoop, LawImu2Dof{
public:
    explicit TestBNO(std::shared_ptr<SAM::Components> robot);
    ~TestBNO() override;
private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    std::shared_ptr<SAM::Components> robot_;
    std::ofstream outputFile_;  // 用于记录数据到文件
    clock::time_point startTime_;
    bool indicator;
    double prev_e1;
    double prev_e3;
    bool indicator_mode;
    bool is_initialized_;
    double roll0_, pitch0_, yaw0_;
    double roll, pitch, yaw;
    double elbow_prev_velocity=0;
    void getQuatFromImu();
    void tareImu();
    LawImu2Dof lawImu_;
    Eigen::Quaterniond quatRecord_;
    RC::RoboClaw roboclaw;    

    double h = 0.01;
    double z1 = 0;
    double z2 = 360*2*3.14*2*0.005*0;
    double z1_plus = 0.0;
    double z2_plus = 0.0;

    double z3 = 0;
    double z4 = 360*2*3.14*2*0.005*0;
    double z3_plus = 0.0;
    double z4_plus = 0.0;

    double prev_imu_position = 0;
    double prev_smooth_imu = 0;
    double first_loop =0;
    double delta_yaw = 0;

    double delta_qy = 0;

    double abs_motor_position_error= 0;
    double prev_motor_position = 0;
    double motor_position = 0;

    // differentiator 函数，返回估计速度（diff_est_vel）
    double differentiateSecondary(double h, double SecondaryAngle);
    double differentiateMain(double h, double MainAngle);

    //const double a0 =  1.398846959200413;
    //const double a1 = -1.3681137528550487;
    //const double b1 = -0.9565366827711749;

    const double a0 =  1.405;
    const double a1 = -1.362;
    const double b1 = -0.938;


    //const double a0 =  1.53;********* 6 0.8
    //const double a1 = -1.47;
    //const double b1 = -0.92;


    //const double a0 =  2.136;
    //const double a1 = -2.131;
    //const double b1 = -0.99;

    double omega_ref_prev = 0;
    double omega_cmd_prev = 0;
    
};

#endif // TESTBNO_H
