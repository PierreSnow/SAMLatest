#ifndef LAWVIVE_H
#define LAWVIVE_H

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include "sam/sam.h"

class LawVive {

public:
    LawVive();
    ~LawVive();
    void setControlMode(int mode);
    void setElbowControlGain(double gain);
    void setWristControlGain(double gain);
    void setElbowDeadzone(double deadzone);
    void setWristDeadzone(double deadzone);
    void setElbowCutoffFrequency(double frequency);
    void setWristCutoffFrequency(double frequency);
    void setInitialRollReference(double roll_ref) {initial_roll_reference_=roll_ref;} // for CEAC state switch
    double getInitialRollReference() {return initial_roll_reference_;}
    void setViveData(VIVE_data_t data) { data_ = data; }
    void setNG_IMUData(double roll, double pitch, double yaw) {
        roll_ = roll;
        pitch_ = pitch;
        yaw_ = yaw;
    }
    void setExecTime(double exec_time) { exec_time_ = exec_time; }
    void setFlexLimit(bool flex_limit) { flex_limit_ = flex_limit; }
    void setExtLimit(bool ext_limit) { ext_limit_ = ext_limit; }
    void setMaxElbowVel(double maxvel) { max_elbow_vel_ = maxvel;}
    bool InitReferencePositions(int vive);
    void CEAC_control_Mode1(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_);
    void CEAC_control_Mode2(int vive, double &elbow_vel_,LedStrip::color &Led_color_);
    void CEAC_control_Mode3(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_);
    void CEAC_control_Mode4(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_);
    void CEAC_control_Mode5(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_);
    double getElbowAngle() const { return elbow_pos_; }
    double getElbowVelocity() const { return elbowVelocity_; }
    double getDeadzoneElbow() const { return deadzoneElbow_; }
    double getCutoffFrequencyElbow() const { return cutoffFrequencyElbow_; }
    double getElbowGain() const { return controlGain_; }
    double getYt() const { return y_t_; }
    double getYref() const { return y_ref_; }
    double getRoll() const { return roll_; }
    double getRollReference() const { return roll_reference_; }
    // Getter functions for quaternions and translation vectors
    Eigen::Quaterniond getQControl() const { return q_control; }
    Eigen::Vector3d getTControl() const { return t_control; }
    Eigen::Quaterniond getQRef() const { return q_ref; }
    Eigen::Vector3d getTRef() const { return t_ref; }
    void get_tracker_pos(int trackerIndex, double(&pos)[3]);

private:
    void getVIVEData();
    void LowPassFilter(double cutoffFrequency, double input, double& output);
    void computeRollPitchYaw(int trackerIndex, double &pitch_output, double &roll_output, double &yaw_output);
    void ComputeRelativeTransformation(double &x, double &y, double &z);
    Eigen::Isometry3d T_initial_; 
    Eigen::Quaterniond q_control;
    Eigen::Vector3d t_control;
    Eigen::Quaterniond q_ref;
    Eigen::Vector3d t_ref;
    int buttonMode_ = 1; // Default to mode 1
    double roll_reference_ = 0.0;
    double pitch_reference_ = 0.0; //not used for now
    double yaw_reference_ = 0.0;
    double roll_ = 0.0;
    double pitch_ = 0.0; //not used for now
    double yaw_ = 0.0;
    double initial_roll_reference_ = 0.0;
    double initial_y_reference_ = 0.0;

    // Control parameters
    double controlGain_ = 3;
    double controlGainWrist_ = 0;
    double deadzoneElbow_ = 2;
    double deadzoneWrist_ = 2;
    double cutoffFrequencyElbow_ = 0.1;
    double cutoffFrequencyWrist_ = 0.0; 

    // Elbow variables
    double elbow_pos_ = 0;
    // Velocity variables
    double elbowVelocity_ = 0;
    double elbowVelocityRead_ = 0;
    double wristVelocity_ = 0;
    double max_elbow_vel_ =35;

    // Reference positions and variables
    double x_ref_ = 0.0;  // Initial x displacement in cm
    double y_ref_ = 0.0;  // Reference y value in cm
    double x_t_ = 0.0;
    double y_t_ = 0.0;
    double z_0 = 0.0;
    double z_t_ = 0.0;
    double z_ref_ = 0.0;
    double z_dist_trackers_ = 1.0;  // Initialize to prevent division by zero
    double forwardBend_ = 0;
    double forwardBend_ref_ = 0;
    double forwardBend_ref2_ = 0;
    double sidewaysBend_ = 0;
    double sidewaysBend_ref_ = 0;
    double sidewaysBend_ref2_ = 0;
    int controlMode_ = 2;
    double exec_time_ = 0.02;
    double flex_limit_ = false;
    double ext_limit_ = false;

    VIVE_data_t data_;
};

#endif // LawVive_H
