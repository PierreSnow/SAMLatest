#include "lawimu2dof.h"
#include <algorithm>
#include <iostream>

LawImu2Dof::LawImu2Dof()
{
}

LawImu2Dof::~LawImu2Dof()
{
}

void LawImu2Dof::setParams(double lambdaToVel, double angThresh)
{
    lambdaToVel_ = lambdaToVel;
    angThresh_ = angThresh;
}

void LawImu2Dof::initialization()
{
    angDof1_ = 0.;
    velDof1_ = 0.;
    angDof2_ = 0.;
    velDof2_ = 0.;

    refQuat_ = Eigen::Quaterniond(0., 0., 0., 0.);
    diffQuat_ = Eigen::Quaterniond(0., 0., 0., 0.);
}

/**
 * @brief Compute reference orientation by buffering and averaging quaternions
 * @param quat Quaternion recorded by IMU
 */
void LawImu2Dof::initialPositions(Eigen::Quaterniond quat, bool normalize)
{
    refQuat_.w() += quat.w();
    refQuat_.x() += quat.x();
    refQuat_.y() += quat.y();
    refQuat_.z() += quat.z();

    if (normalize) {
        refQuat_.w() = refQuat_.w() / c_bufferSize;
        refQuat_.x() = refQuat_.x() / c_bufferSize;
        refQuat_.y() = refQuat_.y() / c_bufferSize;
        refQuat_.z() = refQuat_.z() / c_bufferSize;
        refQuat_ = refQuat_.normalized();
    }
}

/**
 * @brief Compute rotation matrix corresponding to current orientation difference
 * @param quat Current quaternion recorded by IMU
 */
void LawImu2Dof::computeDiffMat(Eigen::Quaterniond quat)
{
    currQuat_ = quat;
    diffQuat_ = refQuat_.conjugate() * currQuat_;
    diffMat_ = diffQuat_.toRotationMatrix();
}

/**
 * @brief Compute joint angles to reproduce current orientation with the two DoFs
 * @param quat Current quaternion recorded by IMU
 * Angles are stored in degrees
 */
void LawImu2Dof::computeJointAngles(double currAngDof1, std::string seq)
{
    // Default IMU reference frame used for calculations:
    //  * X pointing forward, along forearm's axis
    //  * Y pointing left
    //  * Z pointing upward, vertically
    if (seq.compare("xz") == 0) {  // XZ rotation sequence: regular 2-DoF wrist
        // When the forearm is horizontal and both wrist joints are at a zero angle,
        // the right hand is vertical with the palm facing left and thumb pointing up
        // Prono-supination: rotation around X axis (positive in supination)
        angDof1_ = atan2(- diffMat_(1, 2), diffMat_(2, 2)) * 180. / M_PI;
        // Flexion-extension: rotation around Z axis (positive in flexion)
        double changeBasis01 = cos(currAngDof1) * diffMat_(0, 1) + sin(currAngDof1) * diffMat_(0, 2);
        // For wrist flexion, forearm orientation is not expressed relative to the reference frame.
        // Instead, a change of basis is applied to express it relative to the frame obtained after
        // rotating the reference frame around X by the current pronosupination angle
        angDof2_ = atan2(- changeBasis01, diffMat_(0, 0)) * 180. / M_PI;
    }
    else if (seq.compare("zy") == 0) {  // ZY rotation sequence: drill prototype
        // When the base of the drill is horizontal and both joints are at a zero angle,
        // the drill bit is horizontal and facing forward
        // Pan: rotation around Z axis, assimilated to pronosupination
        angDof1_ = atan2(- diffMat_(0, 1), diffMat_(1, 1)) * 180. / M_PI;
        // Tilt: rotation around Y axis, assimilated to flexion-extension
        double changeBasis20 = cos(currAngDof1) * diffMat_(2, 0) + sin(currAngDof1) * diffMat_(2, 1);
        angDof2_ = atan2(- changeBasis20, diffMat_(2, 2)) * 180. / M_PI;
    }
}

double LawImu2Dof::computeJointVelocity(double lambdaToVel, double angThresh, double angDelta)
{
    // Magnitude after applying threshold
    double absAng = std::max(0., abs(angDelta) - angThresh);
    // Rotation speed shares sign of angle
    double vel = lambdaToVel * copysign(absAng, angDelta);

    return vel;
}

void LawImu2Dof::computeJointVelocity(double lambdaToVel, double angThresh, bool isDof1)
{
    if (isDof1) {
        velDof1_ = computeJointVelocity(lambdaToVel, angThresh, angDof1_);
    } else {
        velDof2_ = computeJointVelocity(lambdaToVel, angThresh, angDof2_);
    }
}

void LawImu2Dof::printDiffQuat()
{
    printf("%.2f\t%.2f\t%.2f\t%.2f\n",
           diffQuat_.w(),
           diffQuat_.x(),
           diffQuat_.y(),
           diffQuat_.z());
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
