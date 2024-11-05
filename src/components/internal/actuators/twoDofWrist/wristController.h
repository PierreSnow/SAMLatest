#ifndef TWODOFCONTROLLER_H
#define TWODOFCONTROLLER_H

#include "components/internal/actuators/actuator.h"
#include "utils/threaded_loop.h"
#include <fstream>

class TwoDofWristController : public ThreadedLoop {
public:
    TwoDofWristController(std::shared_ptr<Actuator> pronosup,
                          std::shared_ptr<Actuator> flexor);
    ~TwoDofWristController() override;

    bool calibrateBoth(bool moveToZero=true);
    bool setEncodersZero();
    void stopBoth();
    void setVelocities(double velPronosup, double velFlexor);
    void setVelPronosup(double vel) { setVelocities(vel, flexorVel_); };
    void setVelFlexor(double vel) { setVelocities(pronosupVel_, vel); };
    void sendCommands(std::string args, bool useVelocity=false);
    void updateJointPos();
    void getPositions(bool asJoints);

    bool isCalibrated_ = false;

private:
    static const int c_period = 25;  // [ms]

    // Gear ratio for actuator coupling, expressed as a reduction ratio:
    // flexion speed equals supination speed **divided** by ratio
    // Supination (positive angular speed) is coupled with flexion (positive angular speed)
    static constexpr double c_gearCoupling = 1.;

    // Path to text file where encoder positions are written
    // so that the information is persistent even if SAM crashes
    static const std::string c_encoderMemoryPath;

    // Utility function
    static std::string pad(int val);

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    // Input/output file stream object, opened once during calibration
    std::fstream encoderMemoryFile_;

    // The shared_ptr type is required for the objects to be
    // referenced here and in robot_->joints simultaneously
    // The Actuator type is due to polymorphism in the
    // initialization of wrist actuators in sam.cpp
    std::shared_ptr<Actuator> pronosup_, flexor_;

    bool isLoopActive_ = false;

    // Joints' current angular positions and speeds
    double pronosupVel_, pronosupPos_,  // About X axis, positive = supination
           flexorVel_, flexorPos_;      // About Z axis, positive = flexion
    // For flexor, joint angle and speed can be different from intrinsic
    // (based on single encoder) values because of DoF coupling
};

#endif // TWODOFCONTROLLERS_H