#ifndef CHARACBOWDEN_H
#define CHARACBOWDEN_H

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
};

#endif // CHARACBOWDEN_H