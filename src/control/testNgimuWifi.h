#ifndef TESTNGIMUWIFI_H
#define TESTNGIMUWIFI_H

#include "sam/sam.h"
#include "components/external/ngimu/ngimuWifi.h"
#include "utils/threaded_loop.h"

class TestNgimuWifi : public ThreadedLoop {
public:
    explicit TestNgimuWifi(std::shared_ptr<SAM::Components> robot);
    ~TestNgimuWifi() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
};

#endif // TESTNGIMUWIFI_H
