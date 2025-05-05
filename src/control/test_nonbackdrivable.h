#ifndef TESTNONBACKDRIVABLE_H
#define TESTNONBACKDRIVABLE_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"

class TestNonBackdrivable : public ThreadedLoop{
public:
    explicit TestNonBackdrivable(std::shared_ptr<SAM::Components> robot);
    ~TestNonBackdrivable() override;
private:
    void loop(double dt, clock::time_point time) override;
    std::shared_ptr<SAM::Components> robot_;
    std::ofstream outputFile_;  // 用于记录数据到文件
    clock::time_point startTime_;
};

#endif // TESTBNO_H