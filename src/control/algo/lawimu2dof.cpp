#include "lawimu2dof.h"
#include "utils/log/log.h"
#include <eigen3/Eigen/Geometry>
#include <iostream>
#include <algorithm>

LawImu2Dof::LawImu2Dof()
{
}

LawImu2Dof::~LawImu2Dof()
{
}

void LawImu2Dof::setParams(double lambdaAngToVel, double angThreshold)
{
    lambdaAngToVel_ = lambdaAngToVel;
    angThreshold_ = angThreshold;
}

void LawImu2Dof::initialization()
{
    angPronoSup_ = 0.;
    velPronoSup_ = 0.;
    angFlexExt_ = 0.;
    velFlexExt_ = 0.;

    refQuatForearm_ = Eigen::Quaterniond(0., 0., 0., 0.);
    diffQuatForearm_ = Eigen::Quaterniond(0., 0., 0., 0.);
}

/**
 * @brief Compute reference forearm orientation by buffering and averaging quaternions
 * @param quatForearm Forearm quaternion recorded by IMU
 */
void LawImu2Dof::initialPositions(Eigen::Quaterniond quatForearm, bool normalize)
{
    refQuatForearm_.w() += quatForearm.w();
    refQuatForearm_.x() += quatForearm.x();
    refQuatForearm_.y() += quatForearm.y();
    refQuatForearm_.z() += quatForearm.z();

    if (normalize) {
        refQuatForearm_.w() = refQuatForearm_.w() / c_bufferSize;
        refQuatForearm_.x() = refQuatForearm_.x() / c_bufferSize;
        refQuatForearm_.y() = refQuatForearm_.y() / c_bufferSize;
        refQuatForearm_.z() = refQuatForearm_.z() / c_bufferSize;
        refQuatForearm_ = refQuatForearm_.normalized();
    }
}

/**
 * @brief Compute joint angles to reproduce current forearm orientation with the two wrist DoFs
 * @param quatForearm Current forearm quaternion recorded by IMU
 */
void LawImu2Dof::computeJointAngles(Eigen::Quaterniond quatForearm)
{
    currQuatForearm_ = quatForearm;
    diffQuatForearm_ = refQuatForearm_ * currQuatForearm_.normalized().conjugate();
    diffMatForearm_ = diffQuatForearm_.toRotationMatrix();

    /*
    When the forearm is horizontal and both wrist joints are at a zero angle
    the right hand is vertical with the palm facing left and thumb pointing up
    IMU reference frame used for calculations:
    * X pointing forward, along forearm's axis
    * Y pointing left
    * Z pointing upward, vertically
    */
    // Prono-supination: rotation around X axis
    angPronoSup_ = atan2(- diffMatForearm_(1, 2), diffMatForearm_(2, 2));
    // Flexion-extension: rotation around Z axis
    angFlexExt_ = atan2(- diffMatForearm_(0, 1), diffMatForearm_(0, 0));
}

/**
 * @brief Compute joint velocities to achieve CCC in a naive way: apply a gain to each joint angle independently
 */
void LawImu2Dof::computeJointVelocities()
{
    // Magnitude after applying threshold
    double thPronoSup = std::max(0., abs(angPronoSup_) - angThreshold_);
    // Rotation speed shares sign of angle
    velPronoSup_ = lambdaAngToVel_ * copysign(thPronoSup, angPronoSup_);

    double thFlexExt = std::max(0., abs(angFlexExt_) - angThreshold_);
    velFlexExt_ = lambdaAngToVel_ * copysign(thFlexExt, angFlexExt_);
}

/**
 * @brief Compute joint velocities to achieve CCC, with first DoF's position taken into account when driving second DoF
 */
void LawImu2Dof::computeJointVelocities(double currAngPronoSup)
{
    double thPronoSup = std::max(0., abs(angPronoSup_) - angThreshold_);
    velPronoSup_ = lambdaAngToVel_ * copysign(thPronoSup, angPronoSup_);

    // For wrist flexion, forearm orientation is not expressed relative to the reference frame.
    // Instead, a change of basis is applied to express it relative to the frame obtained after
    // rotating the reference frame around X by the current pronosupination angle
    angFlexExt_ = atan2(- (cos(currAngPronoSup) * diffMatForearm_(0, 1) + sin(currAngPronoSup) * diffMatForearm_(0, 2)), diffMatForearm_(0, 0));
    double thFlexExt = std::max(0., abs(angFlexExt_) - angThreshold_);
    velFlexExt_ = lambdaAngToVel_ * copysign(thFlexExt, angFlexExt_);

    // Alternative process: compute separately possible flexion angles along Z and Y
    // then "blend" them using cos and sin of current pronosupination angle
    // double angFlexAlt = atan2(diffMatForearm_(0, 2), diffMatForearm_(0, 0));
    // double thFlexAlt = std::max(0., abs(angFlexAlt) - angThreshold_);
    // velFlexExt_ = lambdaAngToVel_ * (copysign(thFlexExt, angFlexExt_) * cos(currAngPronoSup) + copysign(thFlexAlt, angFlexAlt) * sin(currAngPronoSup));
}

/**
 * @brief Compute joint velocities with proportional control, where the error is the difference between goal and current joint angles
 */
void LawImu2Dof::computeJointVelocities(double currAngPronoSup, double currAngFlexExt)
{
    double diffPronoSup = angPronoSup_ - currAngPronoSup;
    double thPronoSup = std::max(0., abs(diffPronoSup) - angThreshold_);
    velPronoSup_ = lambdaAngToVel_ * copysign(thPronoSup, diffPronoSup);

    double diffFlexExt = angFlexExt_ - currAngFlexExt;
    double thFlexExt = std::max(0., abs(diffFlexExt) - angThreshold_);
    velFlexExt_ = lambdaAngToVel_ * copysign(thFlexExt, diffFlexExt);
}

void LawImu2Dof::writeDebugData(double debugVals[])
{
    debugVals[0] = angPronoSup_;
    debugVals[1] = angFlexExt_;
    debugVals[2] = velPronoSup_;
    debugVals[3] = velFlexExt_;
}

void LawImu2Dof::displayData()
{
    debug() << "Angles [°] - PronoSup: " << (angPronoSup_ * 180 / M_PI) << " | FlexExt: " << (angFlexExt_ * 180 / M_PI) << "\r\n";
    debug() << "Velocities [°/s] - PronoSup: " << (velPronoSup_ * 180 / M_PI) << " | FlexExt: " << (velFlexExt_ * 180 / M_PI) << "\r\n";
}
