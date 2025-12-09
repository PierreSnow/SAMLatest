#ifndef TESTNGIMU_H
#define TESTNGIMU_H

#include "sam/sam.h"
#include "components/external/ngimu/ngimu.h"
#include "utils/threaded_loop.h"

class TestNgimu : public ThreadedLoop {
public:
    explicit TestNgimu(std::shared_ptr<SAM::Components> robot);
    ~TestNgimu() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;
};

#endif // TESTNGIMU_H
