#ifndef TESTNGIMU_H
#define TESTNGIMU_H

#include "sam/sam.h"
#include "components/external/ngimu/wifi/ngimu_wifi.h"
#include "utils/threaded_loop.h"

class TestNGIMU : public ThreadedLoop {
public:
    explicit TestNGIMU(std::shared_ptr<SAM::Components> robot);
    ~TestNGIMU() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;
};

#endif // TESTBNO_H
