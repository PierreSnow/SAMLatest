#ifndef LAWIMU2DOF_H
#define LAWIMU2DOF_H

#include "math.h"
#include <eigen3/Eigen/Geometry>

class LawImu2Dof {

public:
    // How many timesteps are used to compute IMU reference frame
    static const int c_bufferSize = 10;

    static double computeJointVelocity(double lambdaToVel, double angThresh, double angDelta);
    static void printDiffQuat(Eigen::Quaterniond refQuat, Eigen::Quaterniond quat);

    LawImu2Dof();
    ~LawImu2Dof();

    void setParams(double lambdaToVel, double angThresh);
    void initialization();
    void initialPositions(Eigen::Quaterniond quat, bool normalize);
    void slerpRefQuat(Eigen::Quaterniond quat, double alpha) { refQuat_ = refQuat_.slerp(alpha, quat); }
    // Similar to a leaky integrator but in the space of rotations rather than a Euclidean space
    // newQuat ~ (1 - t) * refQuat + t * quat

    void computeDiffMat(Eigen::Quaterniond quat);
    void conjugateDiffMat(Eigen::Quaterniond quat);
    void computeJointAngles(double currAngDof1 = 0., std::string seq = "xz");
    void computeJointStab(int axisIndex);
    void computeJointVelocity(double lambdaToVel, double angThresh, bool isDof1=true);
    void computeJointVelocities() { computeJointVelocity(lambdaToVel_, angThresh_, true);
                                    computeJointVelocity(lambdaToVel_, angThresh_, false); }

    void setRefQuat(Eigen::Quaterniond quat) { refQuat_ = quat; }
    Eigen::Quaterniond getRefQuat() { return refQuat_; }
    double getDof1Ang() { return angDof1_; }
    double getDof2Ang() { return angDof2_; }
    double getDof1Vel() { return velDof1_; }
    double getDof2Vel() { return velDof2_; }

    void printDiffQuat();

private:
    double lambdaToVel_;  // Gain for converting angles to velocities
    double angThresh_;    // Threshold for joint activation [°]
    double angDof1_, angDof2_;  // Two Euler angles of rotated frame, expressed as joint angles
    double velDof1_, velDof2_;  // Corresponding joint velocities

    // Quaternions describing forearm orientation
    Eigen::Quaternion<double, Eigen::DontAlign> currQuat_;   // Current orientation
    Eigen::Quaternion<double, Eigen::DontAlign> refQuat_;    // Reference orientation
    Eigen::Quaternion<double, Eigen::DontAlign> diffQuat_;   // Rotation from reference to current orientation
    Eigen::Matrix<double, 3, 3, Eigen::DontAlign> diffMat_;  // Corresponding rotation matrix
};

#endif // LAWIMU2DOF_H
