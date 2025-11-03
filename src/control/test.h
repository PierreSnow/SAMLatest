#ifndef TEST_H
#define TEST_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"

class Test : public ThreadedLoop, public MqttUser
{
public:
    Test(std::shared_ptr<SAM::Components> robot);
    ~Test() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    std::shared_ptr<SAM::Components> robot_;
    int cnt_ = 0;
};

#endif // TEST_H
