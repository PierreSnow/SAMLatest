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

void LawImu2Dof::initialization()
{
    angPronoSup = 0.;
    velPronoSup = 0.;
    angFlexExt = 0.;
    velFlexExt = 0.;

    refQuatForearm.w() = 0.;
    refQuatForearm.x() = 0.;
    refQuatForearm.y() = 0.;
    refQuatForearm.z() = 0.;

    diffQuatForearm.w() = 0.;
    diffQuatForearm.x() = 0.;
    diffQuatForearm.y() = 0.;
    diffQuatForearm.z() = 0.;
}

/**
 * @brief Compute reference forearm orientation by buffering and averaging quaternions
 * @param quatForearm Forearm quaternion recorded by IMU
 * @param initStep Current step of buffering process
 * @param initBufferSize Number of buffering steps
 */
void LawImu2Dof::initialPositions(Eigen::Quaterniond quatForearm, int initStep, int initBufferSize)
{
    if (initStep <= initBufferSize) {
        refQuatForearm.w() += quatForearm.w();
        refQuatForearm.x() += quatForearm.x();
        refQuatForearm.y() += quatForearm.y();
        refQuatForearm.z() += quatForearm.z();
    }
    if (initStep == initBufferSize) {
        refQuatForearm.w() = refQuatForearm.w() / initBufferSize;
        refQuatForearm.x() = refQuatForearm.x() / initBufferSize;
        refQuatForearm.y() = refQuatForearm.y() / initBufferSize;
        refQuatForearm.z() = refQuatForearm.z() / initBufferSize;
        refQuatForearm = refQuatForearm.normalized();
    }
}

/**
 * @brief Compute rotation matrix from reference to current orientation
 * @param quatForearm Forearm quaternion recorded by IMU
 */
void LawImu2Dof::rotationMatrices(Eigen::Quaterniond quatForearm)
{
    currQuatForearm = quatForearm;
    diffQuatForearm = refQuatForearm.conjugate() * currQuatForearm.normalized();
    diffMatForearm = diffQuatForearm.toRotationMatrix();
}

/**
 * @brief Control law for both wrist joints
 * @param lambdaAngToVel Gain for converting angles to rotation speeds
 * @param angThreshold Threshold for joint activation [rad]
 */
void LawImu2Dof::controlLawWrist(int lambdaAngToVel, double angThreshold)
{
    // @SM check signs of rotation speeds
    // Prono-supination: rotation around Y axis
    angPronoSup = atan2(- diffMatForearm(2, 0), diffMatForearm(0, 0));
    double diffPronoSup = std::max(0., abs(angPronoSup) - angThreshold);
    // Rotation speed shares sign of angle
    velPronoSup = lambdaAngToVel * copysign(diffPronoSup, angPronoSup);

    // Flexion-extension: rotation around X axis
    angFlexExt = atan2(- diffMatForearm(1, 2), diffMatForearm(1, 1));
    double diffFlexExt = std::max(0., abs(angFlexExt) - angThreshold);
    velFlexExt = lambdaAngToVel * copysign(diffFlexExt, angFlexExt);

    /*
    When the forearm is horizontal and both wrist joints are at a zero angle
    the right hand is vertical with the palm facing left and thumb pointing up
    IMU reference frame used for calculations:
    * X vertical, pointing upwards
    * Y along the forearm's axis, pointing forward
    * Z pointing left
    */
}

void LawImu2Dof::writeDebugData(double debugVals[])
{
    debugVals[0] = angPronoSup;
    debugVals[1] = angFlexExt;
    debugVals[2] = velPronoSup;
    debugVals[3] = velFlexExt;
}

void LawImu2Dof::displayData()
{
    debug() << "Angles [°] - PronoSup: " << (angPronoSup * 180 / M_PI) << " -- FlexExt: " << (angFlexExt * 180 / M_PI) << "\r\n";
    debug() << "Velocities [°/s] - PronoSup: " << (velPronoSup * 180 / M_PI) << " -- FlexExt: " << (velFlexExt * 180 / M_PI) << "\r\n";
}
