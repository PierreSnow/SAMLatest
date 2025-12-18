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
    void resetWristReference() { roll_forearm_reference_ = roll_forearm_; pitch_forearm_reference_ = pitch_forearm_; yaw_forearm_reference_ = yaw_forearm_; roll_forearm_reference_stab_ = wrist_rot_-roll_forearm_; yaw_forearm_ref_stab_ = wrist_flex_-yaw_forearm_; }
    void setWristFlexGainSide(double gain) { p_wrist_flex_side_ = gain; }
    void setWristFlexStabGain(double gain) { p_wrist_flex_stab_ = gain; }
    void setElbowDeadzone(double deadzone) { deadzoneElbow_ = deadzone; }
    void setWristDeadzone(double deadzone) { deadzoneWrist_ = deadzone; }
    void setWristDeadzoneTorso(double deadzone) { deadzoneWrist_ = deadzone; }
    void setElbowCutoffFrequency(double frequency) { cutoffFrequencyElbow_forward_bend_ = frequency; }
    void setWristCutoffFrequency(double frequency) { cutoffFrequencyWrist_ = frequency; }
    
    void setControlMode(int mode) { controlMode_ = mode; }
    void setWristRotation(double rotation) { wrist_rot_ = rotation; }
    void setWristFlexion(double flexion) { wrist_flex_ = flexion; }
    void setExecTime(double exec_time) { exec_time_ = exec_time; }
    void setMaxElbowVel(double maxvel) { max_elbow_vel_ = maxvel;}
    bool InitReferencePositions();
    void CEAC_control_Mode_2Dof(ElbowMode elbow_mode_, WristMode wrist_mode_, double &elbow_vel_,double &wrist_vel_);
    void CEAC_control_Mode_3Dof(ElbowMode elbow_mode_, WristMode wrist_mode_, double &elbow_vel_,double &wrist_vel_, double &flex_vel_);
    void CEAC_control_Mode_Christophe_2Dof(ElbowMode elbow_mode, WristMode wrist_mode, double &elbow_vel_,double &wrist_vel_);
    double getTorsoRoll() const { return roll_torso_; }
    double getTorsoInitialRoll() const { return initial_roll_torso_reference_; }
    double getTorsoReferenceRoll() const { return roll_torso_reference_; }
    double getTorsoPitch() const { return pitch_torso_; }
    double getTorsoReferencePitch() const { return pitch_torso_reference_; }
    double getTorsoYaw() const { return yaw_torso_; }
    double getTorsoReferenceYaw() const { return yaw_torso_reference_; }
    double getHandRoll() const { return roll_forearm_; }
    double getHandReferenceRoll() const { return roll_forearm_reference_; }
    double getHandReferenceRollStab() const { return roll_forearm_reference_stab_; }
    double getHandReferenceYaw() const { return yaw_forearm_reference_; }
    double getHandPitch() const { return pitch_forearm_; }
    double getHandReferencePitch() const { return pitch_forearm_reference_; }
    double getHandYaw() const { return yaw_forearm_; }
    double getHandReferenceYawStab() const { return yaw_forearm_ref_stab_; }
    
    double getElbowVelocity() const { return elbowVelocity_; }
    double getCutoffFrequencyElbow() const { return cutoffFrequencyElbow_forward_bend_; }
    double getElbowGain() const { return controlGain_forward_bend_elbow_; }
    void set_roll_forearm_reference_stab_(double roll) { roll_forearm_reference_stab_ = roll; }
    void set_yaw_forearm_ref_stab_(double yaw) { yaw_forearm_ref_stab_ = yaw; }
    // Getter functions for quaternions and translation vectors
    Eigen::Quaterniond getQControl() const { return q_control; }
    Eigen::Vector3d getTControl() const { return t_control; }
    Eigen::Quaterniond getQRef() const { return q_ref; }
    Eigen::Vector3d getTRef() const { return t_ref; }
    void get_tracker_pos(int trackerIndex, double(&pos)[3]);
    void setSamplingTime(double dt) { dt_ = dt; }

    double getControlGainForwardBendElbow() const { return controlGain_forward_bend_elbow_; }
    double getControlGainSideBendElbow() const { return controlGain_side_bend_elbow_; }
    double getControlGainSideBendWrist() const { return controlGain_side_bend_wrist_; }
    double getControlGainWrist() const { return controlGainWrist_; }
    double getPronoStabGain() const { return p_prono_stab_; }
    double getWristFlexSideGain() const { return p_wrist_flex_side_; }
    double getWristFlexStabGain() const { return p_wrist_flex_stab_; }
    double getDeadzoneElbow() const { return deadzoneElbow_; }
    double getDeadzoneWrist() const { return deadzoneWrist_; }
    double getCutoffFrequencyElbowForwardBend() const { return cutoffFrequencyElbow_forward_bend_; }
    double getCutoffFrequencyWristSideBend() const { return cutoffFrequencyWrist_side_bend_; }
    double getCutoffFrequencyWrist() const { return cutoffFrequencyWrist_; }

    // Shoulder computatations
    bool ShoulderCalibrateQuat(double elbow_rad0 /* e.g., M_PI/2 */);
    void SetTorsoQuat(double w,double x,double y,double z);   // world←torso
    void SetForearmQuat(double w,double x,double y,double z); // world←forearm
    void SetElbowAxisForearm(const Eigen::Vector3d& axis_f);  // unit axis in forearm frame (at calibration)
    void compute_shoulder_angles(double elbow_rad,
                                double& abduction_deg,
                                double& flexion_deg,
                                double& rotation_deg);


private:
    void getVIVEData();
    void LowPassFilter(double cutoffFrequency, double input, double& output);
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
    Eigen::Quaterniond q_control;
    Eigen::Vector3d t_control;
    Eigen::Quaterniond q_ref;
    Eigen::Vector3d t_ref;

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
    double controlGain_side_bend_wrist_ = -12;
    double controlGainWrist_ = 6;
    double p_prono_stab_ = 2;
    double p_wrist_flex_side_ = 4;
    double p_wrist_flex_stab_ = 3;
    double deadzoneElbow_ = 2;
    double deadzoneWrist_ = 2;
    double deadzoneWristTorso_ = 4;
    double cutoffFrequencyElbow_forward_bend_ = 0.1;
    double cutoffFrequencyWrist_side_bend_ = 0.02;
    double cutoffFrequencyWrist_ = 0.1; 

    // Elbow variables
    double elbow_pos_ = 0;
    // Velocity variables
    double elbowVelocity_ = 0;
    double max_elbow_vel_ =35;

    // Reference positions and variables
    int controlMode_ = 2;
    double exec_time_ = 0.02;

    int side_bend_sign_=1;

    double wrist_rot_ = 0.0;
    double roll_forearm_reference_stab_ = 0.0;
    double dt_ = 0.04; //sampling time for low pass filter
    double wrist_flex_ = 0.0;

    VIVE_data_t data_;


    // Shoulder angles computation
    static inline double rad2deg(double r){ return r*180.0/M_PI; }
    static inline double clamp(double v,double lo,double hi){ return std::max(lo,std::min(hi,v)); }
    static inline double wrapPi(double a){ // -> (-pi,pi]
        a = std::fmod(a+M_PI, 2.0*M_PI);
        if(a < 0) a += 2.0*M_PI;
        return a - M_PI;
    }
    static inline double unwrapToPrev(double prev, double now_wrapped){
        const double d = wrapPi(now_wrapped - prev);
        return prev + d;
    }

    Eigen::Quaterniond q_wt_{1,0,0,0}; // world←torso
    Eigen::Quaterniond q_wf_{1,0,0,0}; // world←forearm
    Eigen::Quaterniond q_tf0_{1,0,0,0}; // torso←forearm @ calib
    Eigen::Vector3d    elbow_axis_f_{1,0,0}; // hinge axis in forearm frame (at calib)
    double             elbow_phi0_rad_{M_PI/2.0};
    bool               shoulder_calibrated_{false};

    // Continuous angle state (radians)
    bool   shoulder_angles_init_{false};
    double alpha_prev_{0}, beta_prev_{0}, gamma_prev_{0};
    double abd_prev_{0}, flex_prev_{0}, rot_prev_{0};

    // Smoothing & limits
    double fc_angles_{6.0};        // Hz, first-order LPF on angles
    double max_rate_deg_s_{240.0}; // per-angle rate limit
};

#endif // LawCEAC_H
