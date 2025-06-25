#ifndef TESTBNO_H
#define TESTBNO_H

#include "sam/sam.h"
#include "components/internal/imu/bno055.h"
#include "utils/threaded_loop.h"
#include "algo/lawimu2dof.h"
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
    RC::RoboClaw roboclaw;    
};

#endif // TESTBNO_H
