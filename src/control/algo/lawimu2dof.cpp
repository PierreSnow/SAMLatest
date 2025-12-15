#include "lawimu2dof.h"
#include <algorithm>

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
void LawImu2Dof::computeDiffMat(Eigen::Quaterniond quatForearm)
{
    currQuatForearm_ = quatForearm;
    diffQuatForearm_ = refQuatForearm_.conjugate() * currQuatForearm_;
    diffMatForearm_ = diffQuatForearm_.toRotationMatrix();
}

/**
 * @brief Compute joint angles to reproduce current forearm orientation with the two wrist DoFs
 * @param quatForearm Current forearm quaternion recorded by IMU
 * Angles are stored in degrees
 */
void LawImu2Dof::computeJointAngles(double currAngPronoSup, std::string seq)
{
    /* IMU reference frame used for calculations:
        * X pointing forward, along forearm's axis
        * Y pointing left
        * Z pointing upward, vertically
    */
    if (seq.compare("xz") == 0) {  // XZ rotation sequence: regular 2-DoF wrist
        /* When the forearm is horizontal and both wrist joints are at a zero angle,
           the right hand is vertical with the palm facing left and thumb pointing up */
        // Prono-supination: rotation around X axis
        angPronoSup_ = atan2(- diffMatForearm_(1, 2), diffMatForearm_(2, 2)) * 180. / M_PI;
        // Flexion-extension: rotation around Z axis
        double changeBasis01 = cos(currAngPronoSup) * diffMatForearm_(0, 1) + sin(currAngPronoSup) * diffMatForearm_(0, 2);
        // For wrist flexion, forearm orientation is not expressed relative to the reference frame.
        // Instead, a change of basis is applied to express it relative to the frame obtained after
        // rotating the reference frame around X by the current pronosupination angle
        angFlexExt_ = atan2(- changeBasis01, diffMatForearm_(0, 0)) * 180. / M_PI;
    }
    else if (seq.compare("zy") == 0) {  // ZY rotation sequence: drill prototype
        /* When the base of the drill is horizontal and both joints are at a zero angle,
           the drill bit is horizontal and facing forward */
        // Pan: rotation around Z axis
        angPronoSup_ = atan2(- diffMatForearm_(0, 1), diffMatForearm_(1, 1)) * 180. / M_PI;
        // Tilt: rotation around Y axis
        double changeBasis20 = cos(currAngPronoSup) * diffMatForearm_(2, 0) + sin(currAngPronoSup) * diffMatForearm_(2, 1);
        angFlexExt_ = atan2(- changeBasis20, diffMatForearm_(2, 2)) * 180. / M_PI;
    }
    //printf("%.2f\t\n",
           //angFlexExt_);
    printf("Current angFlexExt_: %.2f\n", angFlexExt_);   
}

void LawImu2Dof::computeJointVelocities(double lambdaToVel, double angThresh)
{
    // Magnitude after applying threshold
    double thPronoSup = std::max(0., abs(angPronoSup_) - angThresh);
    // Rotation speed shares sign of angle
    velPronoSup_ = lambdaToVel * copysign(thPronoSup, angPronoSup_);

    double thFlexExt = std::max(0., abs(angFlexExt_) - angThresh);
    velFlexExt_ = lambdaToVel * copysign(thFlexExt, angFlexExt_);
    //printf("%.2f\t\n",
           //angFlexExt_);    
    printf("Current velFlexExt_: %.2f\n", velFlexExt_);    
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
