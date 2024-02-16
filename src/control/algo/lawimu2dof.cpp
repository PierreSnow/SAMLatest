#include "lawimu2dof.h"
#include "utils/log/log.h"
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
void LawImu2Dof::SetCutOffFreqRef(double fCut)
{
    fCut_ = fCut;
}
void LawImu2Dof::initialization()
{
    angPronoSup_ = 0.;
    angPronoSupRef_ = 0.;
    velPronoSup_ = 0.;
    angFlexExt_ = 0.;
    angFlexExtRef_ = 0.;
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
    diffQuatForearm_ = refQuatForearm_.conjugate() * currQuatForearm_;
    diffMatForearm_ = diffQuatForearm_.toRotationMatrix();

    /*
    When the forearm is horizontal and both wrist joints are at a zero angle
    the right hand is vertical with the palm facing left and thumb pointing up
    IMU reference frame used for calculations:
    * X pointing forward, along forearm's axis
    * Y pointing left
    * Z pointing upward, vertically
    */
    //added by Julian

    // Prono-supination: rotation around X axis
    angPronoSup_ = atan2(- diffMatForearm_(1, 2), diffMatForearm_(2, 2)); 
    // Flexion-extension: rotation around Z axis
    angFlexExt_ = atan2(- diffMatForearm_(0, 1), diffMatForearm_(0, 0));
    // Calculate the rotation around the Y axis (optiTrack y-axis up)
    roty_ = atan2(2 * (diffQuatForearm_.w() * diffQuatForearm_.z() + diffQuatForearm_.x() * diffQuatForearm_.y()), 1 - 2 * (diffQuatForearm_.y() * diffQuatForearm_.y() + diffQuatForearm_.z() * diffQuatForearm_.z()));
    // roty_ = acos(rotationVectorZ(2) / sqrt(rotationVectorZ(0) * rotationVectorZ(0) + rotationVectorZ(2) * rotationVectorZ(2))); //Guillaume version (works for angles between 0 and 180 degrees)
    rotz_ = atan2(2 * (diffQuatForearm_.w() * diffQuatForearm_.z() + diffQuatForearm_.x() * diffQuatForearm_.y()), 1 - 2 * (diffQuatForearm_.y() * diffQuatForearm_.y() + diffQuatForearm_.z() * diffQuatForearm_.z()));
    rotx_ = atan2(2 * (diffQuatForearm_.w() * diffQuatForearm_.x() + diffQuatForearm_.y() * diffQuatForearm_.z()), 1 - 2 * (diffQuatForearm_.x() * diffQuatForearm_.x() + diffQuatForearm_.y() * diffQuatForearm_.y()));

    // Calculate the angle based on the reference quaternion
    Eigen::Matrix3d refMatForearm = refQuatForearm_.toRotationMatrix();
    angPronoSupRef_ = atan2(-refMatForearm(1, 2), refMatForearm(2, 2));
    angFlexExtRef_ = atan2(-refMatForearm(0, 1), refMatForearm(0, 0));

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

void LawImu2Dof::printDiffQuat()
{
    printf("%.2f\t%.2f\t%.2f\t%.2f\n",
           diffQuatForearm_.w(),
           diffQuatForearm_.x(),
           diffQuatForearm_.y(),
           diffQuatForearm_.z());
}

void LawImu2Dof::printDiffQuat(Eigen::Quaterniond refQuat, Eigen::Quaterniond quat)
{
    Eigen::Quaterniond diffQuat = refQuat.conjugate() * quat;
    printf("%.2f\t%.2f\t%.2f\t%.2f\n",
           diffQuat.w(),
           diffQuat.x(),
           diffQuat.y(),
           diffQuat.z());
}
