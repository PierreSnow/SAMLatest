#ifndef LawIMU_WRIST_H
#define LawIMU_WRIST_H

#include "math.h"
#include "eigen_fix.h"
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

class LawIMU_wrist {

public:
    LawIMU_wrist();
    ~LawIMU_wrist();
    void initialization();
    void initialPositions(Eigen::Quaterniond qFA_record, int initCounter, int initCounts);
    void rotationMatrices(Eigen::Quaterniond qFA_record);
    void rotationMatrices2DoF(Eigen::Quaterniond qFA_record, double prono_angle);
    void controlLawWrist(int lambdaW, double thresholdW);
    void controlLawWrist(int lambdaPos, double thresholdPos, int lambdaNeg, double thresholdNeg);
    void writeDebugData(double debug[]);
    void displayData();
    double returnWristVel_deg() { return wristVel * 180. / M_PI; }
    double returnWristFlexVel_deg() { return wristFlexVel * 180. / M_PI; }

private:
    double wristAngle_new, wristFlexAngle_new, theta, theta_new, psi, phi; // euler angles for wrist frame
    double wristVel, wristFlexVel;
    double R11, R12, R13, R21, R22, R23, R31, R32, R33;

    Eigen::Quaternion<double, Eigen::DontAlign> qFA, qFA0, qFA_relative, qHC, qHC_relative; // quaternion of forearm cluster
    Eigen::Matrix<double, 3, 3, Eigen::DontAlign> R, R_FA, R_HC; // term of rotation matrix of hip frame in initial hip frame anf of FA in initial FA frame
    Eigen::Matrix<double, 3, 1, Eigen::DontAlign> ea;
    Eigen::Matrix<double, 3, 1, Eigen::DontAlign> z0, zFA;
};

#endif // LawIMU_WRIST_H
