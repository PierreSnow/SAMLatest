#ifndef TWODOFCONTROLLER_H
#define TWODOFCONTROLLER_H

#include "components/internal/actuators/twoDofWrist/wristActuators.h"
#include "components/internal/gpio/gpio.h"
#include "utils/threaded_loop.h"
#include <fstream>

class TwoDofWristController : public ThreadedLoop {
public:
    TwoDofWristController(std::shared_ptr<TwoDofWrist::Pronosup> pronosup,
                          std::shared_ptr<TwoDofWrist::Flexor> flexor);
    ~TwoDofWristController() override;

    void stopActuators();
    void releaseActuators();
    void setVelocities(double velPronosup, double velFlexor, bool fromLoop=false);
    void setVelPronosup(double vel) { setVelocities(vel, flexorVel_); }
    void setVelFlexor(double vel) { setVelocities(pronosupVel_, vel); }
    void setFeedForward(int cmdPronosup, int cmdFlexor);
    bool calibrateBoth(bool moveToZero=true);
    bool setEncodersZero();

    double getPronosupPos() { return pronosupPos_; }
    double getFlexorPos() { return flexorPos_; }

    bool isCalibrated() { return isCalibrated_; }

private:
    static constexpr double c_period = 10.;  // [ms]

    static const int c_pinGpio = 4;  // GPIO port 4 corresponds to physical pin 7 @SM adapt

    // Gear ratio for actuator coupling, expressed as a reduction ratio:
    // flexion speed equals supination speed **divided** by ratio
    // Supination (positive angular speed) is coupled with flexion (positive angular speed)
    static constexpr double c_gearCoupling = 1.;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void updateJointPos();
    bool checkLimitDirection(double vel, bool forPronosup);
    void printPositions(bool asJoints);
    void sendCommands(std::string args, bool useVelocity=true);

    bool isLoopActive_ = false,
         isFeedForwardActive = false,
         isCalibrated_ = false;
    // Digital input acting as switch to detect when prono-supination
    // joint reaches reference angle during calibration
    GPIO calibSwitch;

    // The shared_ptr type is required for the objects to be
    // referenced here and in robot_->joints simultaneously
    std::shared_ptr<TwoDofWrist::Pronosup> pronosup_;
    std::shared_ptr<TwoDofWrist::Flexor> flexor_;

    // Current encoder positions, and joints' angular positions and speeds
    // About X axis
    double pronEncPos_,   // Positive = pronation
           pronosupPos_,  // Positive = supination
           pronosupVel_;
    // About Z axis
    double flexEncPos_,   // Positive = flexion
           flexorPos_,    // Positive = flexion
           flexorVel_;
    // For flexor, joint angle and speed can be different from intrinsic
    // (based on single encoder) values because of DoF coupling
};

#endif // TWODOFCONTROLLERS_H