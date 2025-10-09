#ifndef LAWCEAC_H
#define LAWCEAC_H

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include "sam/sam.h"

class LawCEAC {

public:
    LawCEAC();
    ~LawCEAC();
    void setViveData(VIVE_data_t data) { data_ = data; }
    void setNG_IMUData(double roll, double pitch, double yaw) { roll_torso_ = roll; pitch_torso_ = pitch; yaw_torso_ = yaw; }
    void setBNO_IMUData(double roll, double pitch, double yaw) { roll_forearm_ = roll; pitch_forearm_ = pitch; yaw_forearm_ = yaw; }
    void setElbowControlGain(double gain) { controlGain_forward_bend_elbow_ = gain; }
    void setWristControlSideGain(double gain) { controlGain_side_bend_wrist_ = gain; }
    void setElbowControlSideGain(double gain) { controlGain_side_bend_elbow_ = gain; }
    void setWristControlGain(double gain) { controlGainWrist_ = gain; }
    void setWristStabGain(double gain) { p_prono_stab_ = gain; }
    void resetTorsoReference() { roll_torso_reference_ = roll_torso_; pitch_torso_reference_ = pitch_torso_; yaw_torso_reference_ = yaw_torso_; initial_roll_torso_reference_ = roll_torso_reference_; }
    void setWristFlexGainSide(double gain) { p_wrist_flex_side_ = gain; }
    void setWristFlexStabGain(double gain) { p_wrist_flex_stab_ = gain; }
    void setElbowDeadzone(double deadzone) { deadzoneElbow_ = deadzone; }
    void setWristDeadzone(double deadzone) { deadzoneWrist_ = deadzone; }
    void setElbowCutoffFrequency(double frequency) { cutoffFrequencyElbow_forward_bend_ = frequency; }
    void setWristCutoffFrequency(double frequency) { cutoffFrequencyWrist_ = frequency; }
    void setControlMode(int mode) { controlMode_ = mode; }
    void setWristRotation(double rotation) { wrist_rot_ = rotation; }
    void setWristFlexion(double flexion) { wrist_flex_ = flexion; }
    void setExecTime(double exec_time) { exec_time_ = exec_time; }
    void setFlexLimit(bool flex_limit) { flex_limit_ = flex_limit; }
    void setExtLimit(bool ext_limit) { ext_limit_ = ext_limit; }
    void setMaxElbowVel(double maxvel) { max_elbow_vel_ = maxvel;}
    bool InitReferencePositions();
    void CEAC_control_Mode_2Dof(ElbowMode elbow_mode_, WristMode wrist_mode_, double &elbow_vel_,double &wrist_vel_);
    void CEAC_control_Mode_3Dof(ElbowMode elbow_mode_, WristMode wrist_mode_, double &elbow_vel_,double &wrist_vel_, double &flex_vel_);
    void CEAC_control_Mode_Christophe_2Dof(ElbowMode elbow_mode, WristMode wrist_mode, double &elbow_vel_,double &wrist_vel_);
    double getElbowAngle() const { return elbow_pos_; }
    double getElbowVelocity() const { return elbowVelocity_; }
    double getDeadzoneElbow() const { return deadzoneElbow_; }
    double getCutoffFrequencyElbow() const { return cutoffFrequencyElbow_forward_bend_; }
    double getElbowGain() const { return controlGain_forward_bend_elbow_; }
    double getYt() const { return y_t_; }
    double getYref() const { return y_ref_; }
    double getRoll() const { return roll_torso_; }
    double getRollReference() const { return roll_torso_reference_; }
    void set_roll_forearm_reference_stab_(double roll) { roll_forearm_reference_stab_ = roll; }
    void set_yaw_forearm_ref_stab_(double yaw) { yaw_forearm_ref_stab_ = yaw; }
    // Getter functions for quaternions and translation vectors
    Eigen::Quaterniond getQControl() const { return q_control; }
    Eigen::Vector3d getTControl() const { return t_control; }
    Eigen::Quaterniond getQRef() const { return q_ref; }
    Eigen::Vector3d getTRef() const { return t_ref; }
    void get_tracker_pos(int trackerIndex, double(&pos)[3]);
    void setSamplingTime(double dt) { dt_ = dt; }


private:
    void getVIVEData();
    void LowPassFilter(double cutoffFrequency, double input, double& output);
    void computeRollPitchYaw(int trackerIndex, double &pitch_output, double &roll_output, double &yaw_output);
    void ComputeRelativeTransformation(double &x, double &y, double &z);
    double shortest_angle_diff(double angle1, double angle2)
    {
        // angle 1 = torso
        // angle 2 = forearm
        double diff = angle2 - angle1;
        while (diff <= -180.0) diff += 360.0;
        while (diff >= 180.0) diff -= 360.0;
        return diff;
    }
    Eigen::Isometry3d T_initial_; 
    Eigen::Quaterniond q_control;
    Eigen::Vector3d t_control;
    Eigen::Quaterniond q_ref;
    Eigen::Vector3d t_ref;
    int buttonMode_ = 1; // Default to mode 1
    double roll_torso_reference_ = 0.0;
    double pitch_torso_reference_ = 0.0; //not used for now
    double yaw_torso_reference_ = 0.0;
    double roll_torso_ = 0.0;
    double pitch_torso_ = 0.0; //not used for now
    double yaw_torso_ = 0.0;
    double roll_forearm_ = 0.0;
    double pitch_forearm_ = 0.0; //not used for now
    double yaw_forearm_ = 0.0;
    double roll_forearm_reference_ = 0.0;
    double pitch_forearm_reference_ = 0.0; //not used for now
    double yaw_forearm_reference_ = 0.0;
    double yaw_forearm_ref_stab_ = 0.0;
    double roll_forearm_ref_stab_ = 0.0;
    double initial_roll_torso_reference_ = 0.0;
    double initial_y_reference_ = 0.0;
    double shoulder_rot_reference_ = 0.0;

    // Control parameters
    double controlGain_forward_bend_elbow_ = 3;
    double controlGain_side_bend_elbow_ = 5;
    double controlGain_side_bend_wrist_ = -8;
    double controlGainWrist_ = 5;
    double p_prono_stab_ = 2;
    double p_wrist_flex_side_ = 4;
    double p_wrist_flex_stab_ = 3;
    double deadzoneElbow_ = 2;
    double deadzoneWrist_ = 3;
    double cutoffFrequencyElbow_forward_bend_ = 0.1;
    double cutoffFrequencyElbow_side_bend_ = 0.03;
    double cutoffFrequencyWrist_ = 0.1; 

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

    int side_bend_sign_=1;

    double wrist_rot_ = 0.0;
    double roll_forearm_reference_stab_ = 0.0;
    double dt_ = 0.02; //sampling time for low pass filter
    double wrist_flex_ = 0.0;

    VIVE_data_t data_;
};

#endif // LawCEAC_H
