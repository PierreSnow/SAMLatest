#include "drillStab.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include <list>
#include <numeric>

DrillStab::DrillStab(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("DrillStab", 0.04)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.wormGearPan,
                   robot_->joints.wormGearTilt,
                   robot_->sensors.bnoImu))
        throw std::runtime_error("DrillStab is missing components");

    _menu->set_code("drillstab");
    _menu->set_description("Drill in stabilization mode");
    _menu->add_item(robot_->joints.wormGearPan->menu());
    _menu->add_item(robot_->joints.wormGearTilt->menu());
    _menu->add_item("kp", "Set proportional gain", [this](std::string arg) { kP_ = std::stod(arg); });
}

DrillStab::~DrillStab()
{
    stop_and_join();
}

bool DrillStab::setup()
{
    if (!robot_->joints.wormGearPan->is_calibrated())
        robot_->joints.wormGearPan->calibrate();
    if (!robot_->joints.wormGearTilt->is_calibrated())
        robot_->joints.wormGearTilt->calibrate();

    // Set reference frame for IMU
    tareImu();

    cnt_ = 0;
    startTime_ = clock::now();

    return true;
}

void DrillStab::cleanup()
{
    // Stop all actuators
    robot_->joints.wormGearPan->forward(0);
    robot_->joints.wormGearTilt->forward(0);
}

void DrillStab::loop(double dt, clock::time_point time)
{
    // Read current forearm orientation from IMU
    getQuatFromImu();

    // Compute target joint angles
    lawImu_.conjugateDiffMat(quatRecord_);
    lawImu_.computeJointStab(0);  // Joint angles that stabilize end-effector's X axis
    // lawImu_.computeJointAngles(0., "zy");
    // For each joint, velocity is given by proportional controller
    // with respect to target angle
    double panDelta = lawImu_.getDof1Ang() - robot_->joints.wormGearPan->pos();
    double panVel = LawImu2Dof::computeJointVelocity(kP_, angThresh_, panDelta);
    // Adjust sign of angular position and velocity to account for motor orientation
    double tiltDelta = lawImu_.getDof2Ang() + robot_->joints.wormGearTilt->pos();
    double tiltVel = - LawImu2Dof::computeJointVelocity(kP_, angThresh_, tiltDelta);

    // Short pause before sending motor commands to prevent saturating serial port
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    robot_->joints.wormGearPan->set_velocity_safe(panVel);
    robot_->joints.wormGearTilt->set_velocity_safe(tiltVel);

    if (cnt_ % 10 == 0) {
        double timeDelta = (time - startTime_).count() / 1000000.;  // [ms]
        printf("%.0f\t%.2f\t%.2f\n", timeDelta, panDelta, tiltDelta);
    }

    cnt_++;
}

void DrillStab::getQuatFromImu()
{
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
}

void DrillStab::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
