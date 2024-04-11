#ifndef LAWIMU2DOF_H
#define LAWIMU2DOF_H

#include "math.h"
#include "eigen_fix.h"
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

class LawImu2Dof {

public:
    // How many timesteps are used to compute IMU reference frame
    static const int c_bufferSize = 10;

    LawImu2Dof();
    ~LawImu2Dof();

    void setParams(double lambdaAngToVel, double angThreshold);
    void SetCutOffFreqRef(double fCut);
    void initialization();
    void initialPositions(Eigen::Quaterniond quatForearm, bool normalize);

    void computeJointAngles(Eigen::Quaterniond quatForearm);
    void computeJointVelocities();
    void computeJointVelocities(double currAngPronoSup);
    void computeJointVelocities(double currAngPronoSup, double currAngFlexExt);

    void printDiffQuat();
    void printDiffQuat(Eigen::Quaterniond refQuat, Eigen::Quaterniond quat);

    double getPronoSupAng() { return angPronoSup_ * 180. / M_PI; }
    double getFlexExtAng() { return angFlexExt_ * 180. / M_PI; }
    double getPronoSupAngRef() { return angPronoSupRef_ * 180. / M_PI; }
    double getFlexExtAngRef() { return angFlexExtRef_ * 180. / M_PI; }
    double getPronoSupVel() { return velPronoSup_ * 180. / M_PI; }
    double getFlexExtVel() { return velFlexExt_ * 180. / M_PI; }
    double getAngRotationX() { return rotx_ * 180. / M_PI; }
    double getAngRotationY() { return roty_ * 180. / M_PI; }
    double getAngRotationZ() { return rotz_ * 180. / M_PI; }
    Eigen::Quaternion<double, Eigen::DontAlign> getDiffQuatForearm(){return diffQuatForearm_;}
    Eigen::Quaternion<double, Eigen::DontAlign> getRefQuatForearm(){return refQuatForearm_;}
    Eigen::Quaternion<double, Eigen::DontAlign> getCurrQuatForearm(){return currQuatForearm_;}

private:
    double lambdaAngToVel_;  // Gain for converting angles to velocities
    double angThreshold_;    // Threshold for joint activation [rad]
    double angPronoSup_, angFlexExt_;  // Two Euler angles of hand frame, expressed as wrist joint angles
    double angFlexExtFilt_,angPronoSupFilt_; // filtered flex/ext angles and filtered pronosup angles
    double fCut_;  // Cutoff frequency for low-pass filter 
    double angPronoSupRef_, angFlexExtRef_;  // Two Euler angles of hand frame reference, expressed as wrist joint angles
    double velPronoSup_, velFlexExt_;  // Corresponding wrist joint velocities
    double rotx_, roty_, rotz_;  //  angles of forearm orientation

    // Quaternions describing forearm orientation
    Eigen::Quaternion<double, Eigen::DontAlign> currQuatForearm_;   // Current orientation
    Eigen::Quaternion<double, Eigen::DontAlign> refQuatForearm_;    // Reference orientation
    Eigen::Quaternion<double, Eigen::DontAlign> diffQuatForearm_;   // Rotation from reference to current orientation
    Eigen::Matrix<double, 3, 3, Eigen::DontAlign> diffMatForearm_;  // Corresponding rotation matrix
};

#endif // LAWIMU2DOF_H
