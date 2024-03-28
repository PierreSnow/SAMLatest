#ifndef CYBBENCH_H
#define CYBBENCH_H

#include "sam/sam.h"
#include "control/algo/lawimu_wrist.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"


class CybBench : public ThreadedLoop, public MqttUser {
public:
    explicit CybBench(std::shared_ptr<SAM::Components> robot);
    ~CybBench() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    clock::time_point startTime_;
    double elbowSpeed_ = 15;

    std::shared_ptr<SAM::Components> robot_;
};

#endif // CYBBENCH_H
