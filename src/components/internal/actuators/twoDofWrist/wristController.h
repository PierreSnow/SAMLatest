#ifndef TWODOFCONTROLLER_H
#define TWODOFCONTROLLER_H

#include "components/internal/actuators/actuator.h"
#include "utils/threaded_loop.h"

class TwoDofWristController : public ThreadedLoop {
public:
    TwoDofWristController(std::shared_ptr<Actuator> pronosup,
                          std::shared_ptr<Actuator> flexor);
    ~TwoDofWristController() override;

    bool calibrateBoth();
    void stopBoth();
    void setVelocities(double velPronosup, double velFlexor);
    void setVelPronosup(double vel) { setVelocities(vel, flexorVel_); };
    void setVelFlexor(double vel) { setVelocities(pronosupVel_, vel); };
    void sendCommands(std::string args, bool useVelocity=false);
    void updateJointPos();

private:
    // Path to text file where encoder positions are written
    // so that the information is persistent even if SAM crashes
    static const std::string c_encoderMemoryPath;
    static const int c_period = 100;  // [ms]
    // Gear ratio for actuator coupling:
    // Supination (positive angular speed) is coupled with flexion (positive angular speed)
    static constexpr double c_gearCoupling = 1.;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    // The shared_ptr type is required for the objects to be
    // referenced here and in robot_->joints simultaneously
    // The Actuator type is due to polymorphism in the
    // initialization of wrist actuators in sam.cpp
    std::shared_ptr<Actuator> pronosup_, flexor_;

    bool isCalibrated_ = false,
         isLoopActive_ = false;

    // Joints' current angular positions and speeds
    double pronosupVel_, pronosupPos_,  // About X axis, positive = supination
           flexorVel_, flexorPos_;      // About Z axis, positive = flexion
    // For flexor, joint angle and speed can be different from intrinsic
    // (based on single encoder) values because of DoF coupling
};

#endif // TWODOFCONTROLLERS_H