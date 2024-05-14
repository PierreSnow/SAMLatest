#include "drillCCC.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <list>
#include <numeric>

DrillCCC::DrillCCC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Drill CCC", 0.02)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.wormGearPan,
                   robot_->joints.wormGearTilt,
                   robot_->sensors.bnoImu))
        throw std::runtime_error("DrillCCC is missing components");

    _menu->set_code("drill");
    _menu->set_description("Drill driven with 2-DoF CCC");
    _menu->add_item(robot_->joints.wormGearPan->menu());
    _menu->add_item(robot_->joints.wormGearTilt->menu());
    _menu->add_item("lp", "Set low-pass alpha", [this](std::string arg) { if (arg.length() > 0) lowPassAlpha_ = std::stod(arg) ; });

    lawImu_.setParams(2., 5. * M_PI / 180.);  // Parameters for IMU-based control law
}

DrillCCC::~DrillCCC()
{
    stop_and_join();
}

bool DrillCCC::setup()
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

void DrillCCC::cleanup()
{
    // Stop all actuators
    robot_->joints.wormGearPan->forward(0);
    robot_->joints.wormGearTilt->forward(0);
}

void DrillCCC::loop(double dt, clock::time_point time)
{
    // Read current forearm orientation from IMU
    getQuatFromImu();

    // Compute angular velocities to compensate measured IMU orientation offset
    double currPanPos = robot_->joints.wormGearPan->read_encoder_position() / c_encoderPanGain;
    lawImu_.computeDiffMat(quatRecord_);
    lawImu_.computeJointAngles(currPanPos, "zy");
    lawImu_.computeJointVelocities();
    double panVel = lawImu_.getPronoSupVel();
    // Change sign to account for motor orientation
    double tiltVel = - lawImu_.getFlexExtVel();

    // Operate pan and tilt actuators accordingly
    robot_->joints.wormGearPan->set_velocity_safe(panVel);
    robot_->joints.wormGearTilt->set_velocity_safe(tiltVel);

    if (cnt_ % 25 == 0) {
        double timeDelta = (time - startTime_).count() / 1000000.;
        printf("%.1f\t\t%.2f\t%.2f\n", timeDelta, lawImu_.getPronoSupAng(), lawImu_.getFlexExtAng());
    }

    // Update reference posture with spherical linear interpolation
    lawImu_.slerpRefQuat(quatRecord_, lowPassAlpha_);

    cnt_++;
}

void DrillCCC::getQuatFromImu()
{
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
}

void DrillCCC::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
