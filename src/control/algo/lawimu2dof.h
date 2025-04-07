#ifndef LAWIMU2DOF_H
#define LAWIMU2DOF_H

#include "math.h"
#include <eigen3/Eigen/Geometry>

class LawImu2Dof {

public:
    // How many timesteps are used to compute IMU reference frame
    static const int c_bufferSize = 10;

    LawImu2Dof();
    ~LawImu2Dof();

    void setParams(double lambdaToVel, double angThresh);
    void initialization();
    void initialPositions(Eigen::Quaterniond quatForearm, bool normalize);
    void slerpRefQuat(Eigen::Quaterniond quat, double alpha) { refQuatForearm_ = refQuatForearm_.slerp(alpha, quat); }
    // Similar to a leaky integrator but in the space of rotations rather than a Euclidean space

    void computeDiffMat(Eigen::Quaterniond quatForearm);
    void computeJointAngles(double currAngPronoSup = 0., std::string seq = "xz");
    void computeJointVelocity(double lambdaToVel, double angThresh, bool isPronoSup=true);
    void computeJointVelocities() { computeJointVelocity(lambdaToVel_, angThresh_, true);
                                    computeJointVelocity(lambdaToVel_, angThresh_, false); }

    void printDiffQuat();
    void printDiffQuat(Eigen::Quaterniond refQuat, Eigen::Quaterniond quat);

    double getPronoSupAng() { return angPronoSup_; }
    double getFlexExtAng() { return angFlexExt_; }
    double getPronoSupVel() { return velPronoSup_; }
    double getFlexExtVel() { return velFlexExt_; }

private:
    double lambdaToVel_;  // Gain for converting angles to velocities
    double angThresh_;    // Threshold for joint activation [°]
    double angPronoSup_, angFlexExt_;  // Two Euler angles of hand frame, expressed as wrist joint angles
    double velPronoSup_, velFlexExt_;  // Corresponding wrist joint velocities

    // Quaternions describing forearm orientation
    Eigen::Quaternion<double, Eigen::DontAlign> currQuatForearm_;   // Current orientation
    Eigen::Quaternion<double, Eigen::DontAlign> refQuatForearm_;    // Reference orientation
    Eigen::Quaternion<double, Eigen::DontAlign> diffQuatForearm_;   // Rotation from reference to current orientation
    Eigen::Matrix<double, 3, 3, Eigen::DontAlign> diffMatForearm_;  // Corresponding rotation matrix
};

#endif // LAWIMU2DOF_H
