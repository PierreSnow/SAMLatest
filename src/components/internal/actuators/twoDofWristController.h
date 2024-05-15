#ifndef TWODOFCONTROLLER_H
#define TWODOFCONTROLLER_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"

class TwoDofWristController : public ThreadedLoop {
public:
    TwoDofWristController(std::shared_ptr<SAM::Components> robot);
    ~TwoDofWristController() override;

    void calibrateBoth();
    void setVelocities(double velPronosup, double velFlexor);
    void setFeedforward(std::string args);
    double getActualFlexorPos();

private:
    static const int c_period = 100;  // [ms]
    // Actuator coupling
    static const unsigned int c_gearCoupling = 1;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    bool isCalibrated_ = false;

    double pronosupVel_,
           flexorVel_;
};

#endif // TWODOFCONTROLLERS_H