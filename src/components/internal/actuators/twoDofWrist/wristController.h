#ifndef TWODOFCONTROLLER_H
#define TWODOFCONTROLLER_H

#include "components/internal/actuators/actuator.h"
#include "utils/threaded_loop.h"

class TwoDofWristController : public ThreadedLoop {
public:
    TwoDofWristController(std::shared_ptr<Actuator> pronosup,
                          std::shared_ptr<Actuator> flexor);
    ~TwoDofWristController() override;

    void calibrateBoth();
    void stopBoth();
    void setVelocities(double velPronosup, double velFlexor);
    void setVelPronosup(double vel) { setVelocities(vel, flexorVel_); };
    void setVelFlexor(double vel) { setVelocities(pronosupVel_, vel); };
    void sendCommands(std::string args, bool useVelocity=false);
    double getActualFlexorPos();

private:
    static const int c_period = 100;  // [ms]
    // Gear ratio for actuator coupling: supination (positive angular speed)
    // is coupled with flexion (positive angular speed)
    static constexpr double c_gearCoupling = 1.;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<Actuator> pronosup_,
                              flexor_;

    bool isCalibrated_ = false,
         isLoopActive_ = false;

    // Joints' current angular speeds
    double pronosupVel_,  // About X axis, positive = supination
           flexorVel_;    // About Z axis, positive = flexion
    // For flexor, joint speed can be different from intrinsic (encoder-based) speed because of DoF coupling
};

#endif // TWODOFCONTROLLERS_H