#ifndef LAWIMU2DOF_H
#define LAWIMU2DOF_H

#include "math.h"
#include "eigen_fix.h"
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

class LawImu2Dof {

public:
    LawImu2Dof();
    ~LawImu2Dof();
    void initialization();
    void initialPositions(Eigen::Quaterniond quatForearm, int initStep, int initBufferSize);
    void rotationMatrices(Eigen::Quaterniond quatForearm);
    void controlLawWrist(int lambdaAngToVel, double angThreshold);
    void writeDebugData(double debugVals[]);
    void displayData();
    double getPronoSupVel() { return velPronoSup * 180. / M_PI; }
    double getFlexExtVel() { return velFlexExt * 180. / M_PI; }

private:
    double angPronoSup, angFlexExt;  // Two Euler angles of hand frame, expressed as wrist joint angles
    double velPronoSup, velFlexExt;  // Corresponding wrist joint velocities

    // Quaternions describing forearm orientation
    Eigen::Quaternion<double, Eigen::DontAlign> currQuatForearm;   // Current orientation
    Eigen::Quaternion<double, Eigen::DontAlign> refQuatForearm;    // Reference orientation
    Eigen::Quaternion<double, Eigen::DontAlign> diffQuatForearm;   // Rotation from reference to current orientation
    Eigen::Matrix<double, 3, 3, Eigen::DontAlign> diffMatForearm;  // Corresponding rotation matrix
};

#endif // LAWIMU2DOF_H
