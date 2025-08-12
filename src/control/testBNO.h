#ifndef TESTBNO_H
#define TESTBNO_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "components/internal/imu/bno055.h"
#include "utils/threaded_loop.h"

class TestBNO : public ThreadedLoop {
public:
    explicit TestBNO(std::shared_ptr<SAM::Components> robot);
    ~TestBNO() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;

    clock::time_point startTime_;
};

#endif // TESTBNO_H
