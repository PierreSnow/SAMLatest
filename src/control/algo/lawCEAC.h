#ifndef LAWCEAC_H
#define LAWCEAC_H

#include <cmath>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include "sam/sam.h"

class LawCEAC {

public:
    LawCEAC();
    ~LawCEAC();
    void printGains() {
        std::cout << "ELBOW:" << std::endl;
        std::cout << std::setw(35) << std::left << "Trunk Elbow Gain [g1]:" 
              << std::setw(8) << std::right << controlGain_torso_elbow_ 
              << " | f_c (functional) [f1]: " << std::setw(6) << fc_torso_parallel_func_
              << " | f_c (compensatory) [f2]: " << std::setw(6) << fc_torso_parallel_comp_
              << " | Deadzone [d1]: " << std::setw(4) << deadzone_torso_parallel_ << std::endl;

        std::cout << "WRIST:" << std::endl;
        std::cout << std::setw(35) << std::left << "Trunk Wrist Gain [g3]:" 
              << std::setw(8) << std::right << controlGain_torso_wrist_ 
              << " | f_c (orthogonal) [f3]: " << std::setw(6) << fc_torso_orthoghonal_ 
              << " | Deadzone [d3]: " << std::setw(4) << deadzone_torso_orthoghonal_ << std::endl;
        std::cout << std::setw(35) << std::left << "Forearm Wrist Gain [g4]:" 
              << std::setw(8) << std::right << controlGain_forearm_wrist_ 
              << " | f_c (forearm) [f4]: " << std::setw(6) << fc_forearm_ 
              << " | Deadzone [d2]: " << std::setw(4) << deadzone_forearm_ << std::endl;
    
        std::cout << std::endl;
        std::cout << "SHOULDER:" << std::endl;
        std::cout << std::setw(35) << std::left << "Torso Humerus Rotation Gain [g5]:" 
              << std::setw(8) << std::right << controlGain_torso_rotation_shoulder_ 
              << " | f_c (torso) [f5]: " << std::setw(6) << fc_torso_rotation_ 
              << " | Deadzone [d4]: " << std::setw(4) << deadzone_torso_rotation_ << std::endl;
        std::cout << std::setw(35) << std::left << "Humerus Humerus Rotation Gain [g6]:" 
              << std::setw(8) << std::right << controlGain_humerus_rotation_shoulder_ 
              << " | f_c (humerus) [f6]: " << std::setw(6) << fc_humerus_rotation_ 
              << " | Deadzone [d5]: " << std::setw(4) << deadzone_humerus_rotation_ << std::endl;
    }
    void setExecTime(double exec_time) { dt_ = exec_time; }
    
    void updateWristPosition(double wrist_rot) { wrist_pos_ = wrist_rot; }
    void updateShoulderPosition(double shoulder_rot) {shoulder_pos_ = shoulder_rot; }
    
    void set_HipOrientation(float* quat) { q_hip_[0] = quat[0]; q_hip_[1] = quat[1]; q_hip_[2] = quat[2]; q_hip_[3] = quat[3]; }    
    void set_TorsoOrientation(float* quat) { q_torso_[0] = quat[0]; q_torso_[1] = quat[1]; q_torso_[2] = quat[2]; q_torso_[3] = quat[3]; }
    void set_HumerusOrientation(float* quat) { q_humerus_[0] = quat[0]; q_humerus_[1] = quat[1]; q_humerus_[2] = quat[2]; q_humerus_[3] = quat[3]; }
    void set_ForearmOrientation(double* quat) { q_forearm_[0] = quat[0]; q_forearm_[1] = quat[1]; q_forearm_[2] = quat[2]; q_forearm_[3] = quat[3]; }
    
    void SetInitialTorsoOrientation(float* quat) {q_torso_initial_[0] = quat[0]; q_torso_initial_[1] = quat[1]; q_torso_initial_[2] = quat[2]; q_torso_initial_[3] = quat[3];}
    void SetInitialHumerusOrientation(float* quat) {q_humerus_initial_[0] = quat[0]; q_humerus_initial_[1] = quat[1]; q_humerus_initial_[2] = quat[2]; q_humerus_initial_[3] = quat[3];}
    void SetInitialForearmOrientation(double* quat) {q_forearm_initial_[0] = quat[0]; q_forearm_initial_[1] = quat[1]; q_forearm_initial_[2] = quat[2]; q_forearm_initial_[3] = quat[3];}

    void setControlMode(int mode) { controlMode_ = mode; }
    void setMaxElbowVel(double maxvel) { max_elbow_vel_ = maxvel;}
    void setMaxWristVel(double maxvel) { /*max_wrist_vel_ = maxvel;*/}

    void CEAC_control_Mode_3Dof(ElbowMode elbow_mode_, WristMode wrist_mode_, double &shoulder_vel_, double &elbow_vel_, double &wrist_vel_);

    void setSamplingTime(double dt) { dt_ = dt; }

    // Getter functions for control parameters
    double getControlGainTorsoElbow() const { return controlGain_torso_elbow_; }
    double getControlGainTorsoWrist() const { return controlGain_torso_wrist_; }
    double getControlGainForearmWrist() const { return controlGain_forearm_wrist_; }
    double getControlGainTorsoRotationShoulder() const { return controlGain_torso_rotation_shoulder_; }
    double getControlGainHumerusRotationShoulder() const { return controlGain_humerus_rotation_shoulder_; }
    
    double getDeadzoneTorsoParallel() const { return deadzone_torso_parallel_; }
    double getDeadzoneTorsoOrthogonal() const { return deadzone_torso_orthoghonal_; }
    double getDeadzoneForearm() const { return deadzone_forearm_; }
    double getDeadzoneTorsoRotation() const { return deadzone_torso_rotation_; }
    double getDeadzoneHumerusRotation() const { return deadzone_humerus_rotation_; }
    
    double getFcTorsoParallelFunc() const { return fc_torso_parallel_func_; }
    double getFcTorsoParallelComp() const { return fc_torso_parallel_comp_; }
    double getFcTorsoOrthogonal() const { return fc_torso_orthoghonal_; }
    double getFcTorsoRotation() const { return fc_torso_rotation_; }
    double getFcHumerusRotation() const { return fc_humerus_rotation_; }
    double getFcForearm() const { return fc_forearm_; }

    // Setter functions for control parameters
    void setControlGainTorsoElbow(double gain) { controlGain_torso_elbow_ = gain; }
    void setControlGainTorsoWrist(double gain) { controlGain_torso_wrist_ = gain; }
    void setControlGainForearmWrist(double gain) { controlGain_forearm_wrist_ = gain; }
    void setControlGainTorsoRotationShoulder(double gain) { controlGain_torso_rotation_shoulder_ = gain; }
    void setControlGainHumerusRotationShoulder(double gain) { controlGain_humerus_rotation_shoulder_ = gain; }
    
    void setDeadzoneTorsoParallel(double dz) { deadzone_torso_parallel_ = dz; }
    void setDeadzoneTorsoOrthogonal(double dz) { deadzone_torso_orthoghonal_ = dz; }
    void setDeadzoneForearm(double dz) { deadzone_forearm_ = dz; }
    void setDeadzoneTorsoRotation(double dz) { deadzone_torso_rotation_ = dz; }
    void setDeadzoneHumerusRotation(double dz) { deadzone_humerus_rotation_ = dz; }
    
    void setFcTorsoParallelFunc(double fc) { fc_torso_parallel_func_ = fc; }
    void setFcTorsoParallelComp(double fc) { fc_torso_parallel_comp_ = fc; }
    void setFcTorsoOrthogonal(double fc) { fc_torso_orthoghonal_ = fc; }
    void setFcTorsoRotation(double fc) { fc_torso_rotation_ = fc; }
    void setFcHumerusRotation(double fc) { fc_humerus_rotation_ = fc; }
    void setFcForearm(double fc) { fc_forearm_ = fc; }

    double getParallelTorsoReference() const { return parallel_component_ref_; }
    double getOrthogonalTorsoReference() const { return orthogonal_component_ref_; }
    double getRollForearmReference() const { return roll_forearm_ref_; }
    double getInitialRollTorsoReference() const { return initial_roll_torso_ref_; }

    void resetReferences() {
        parallel_component_ref_ = parallel_component_;
        orthogonal_component_ref_ = orthogonal_component_;
        yaw_torso_ref_ = yaw_torso_;
        roll_forearm_ref_ = roll_forearm_;
        roll_humerus_ref_ = roll_humerus_;
        pitch_humerus_ref_ = pitch_humerus_;
        yaw_humerus_ref_ = yaw_humerus_;
    }
    void resetInitialReferences() {
        initial_roll_torso_ref_ = roll_torso_;
    }

private:
    double ApplyDeadzone(double value, double deadzone) const
    {
        if (std::abs(value) <= deadzone) {
            return 0.0;
        }
        return value - std::copysign(deadzone, value);
    }
    double ApplySaturationAbs(double value, double max_abs) const
    {
        if (std::abs(value) >= max_abs) {
            return std::copysign(max_abs, value);
        }
        return value;
    }
    void LowPassFilter(double cutoffFrequency, double input, double& output);
    void ComputeRelativeTransformation(double &x, double &y, double &z);
    void ComputeAnatomicalRotations();
    void printQuaternionsAndAnatomicalAngles();
    double shortest_angle_diff(double angle1, double angle2)
    {
        // angle 1 = torso
        // angle 2 = forearm
        double diff = angle2 - angle1;
        while (diff <= -180.0) diff += 360.0;
        while (diff >= 180.0) diff -= 360.0;
        return diff;
    }

    double shoulder_rot_ = 0; 
    // hip
    double q_hip_[4];
    double roll_hip_ = 0.0;
    double pitch_hip_ = 0.0;
    double yaw_hip_ = 0.0;
    // torso
    double q_torso_[4];
    double q_torso_initial_[4];
    double roll_torso_ = 0.0;
    double pitch_torso_ = 0.0;
    double yaw_torso_ = 0.0;
    double yaw_torso_ref_ = 0.0;
    double yaw_torso_rel_ = 0.0; // relative to hip
    double parallel_component_ = 0.0;
    double parallel_component_ref_ = 0.0;
    double orthogonal_component_=0.0;
    double orthogonal_component_ref_ = 0.0;
    // humerus
    double q_humerus_[4];
    double q_humerus_initial_[4];
    double roll_humerus_ = 0.0;
    double roll_humerus_ref_ = 0.0;
    double pitch_humerus_=0.0;
    double pitch_humerus_ref_=0.0;
    double yaw_humerus_ = 0.0;
    double yaw_humerus_ref_ = 0.0;
    double yaw_humerus_rel_ = 0.0; // relative to hip
    // forearm
    double q_forearm_[4];
    double q_forearm_initial_[4];
    double roll_forearm_ = 0.0;
    double roll_forearm_ref_ = 0.0;
    double initial_roll_torso_ref_ ;
    double prev_roll_forearm_ = 0.0;
    double yaw_forearm_ = 0.0;

    // Not used for now
    double pitch_forearm_= 0.0;

    //// CONTROL PARAMETERS ////
    // GAINS (lambda)
    double controlGain_torso_elbow_ = -4;
    double controlGain_torso_wrist_ = -3.5;
    double controlGain_forearm_wrist_ = 3.0;
    double controlGain_torso_rotation_shoulder_ = 2.0;
    double controlGain_humerus_rotation_shoulder_ = 3.0;
    // DEADZONES (zeta)
    double deadzone_torso_parallel_ = 2;
    double deadzone_torso_orthoghonal_ = 1;
    double deadzone_forearm_ = 2;
    double deadzone_torso_rotation_ = 15;
    double deadzone_humerus_rotation_ = 6;

    // CUT OFF FREQUENCIES (f_c)
    double fc_torso_parallel_func_ = 0.1; // trunk bending interpreted as functional 
    double fc_torso_parallel_comp_ = 0.05; // trunk bending interpreted as compensatory
    double fc_torso_orthoghonal_ = 0.05; //compensatory => not shoulder rotation dependent
    double fc_torso_rotation_ = 0.03; //compensatory
    double fc_humerus_rotation_ = 0.1; //functional/synergy ??
    double fc_forearm_ = 0.2;

    // Elbow variables
    double elbow_pos_ = 0;
    // Velocity variables
    double elbowVelocity_ = 0;
    double shoulder_velocity_=0;
    double wrist_velocity_=0;
    double max_elbow_vel_ = 200.0;
    double max_wrist_vel_ = 1000.0;
    double max_shoulder_vel_ = 150.0;

    // Reference positions and variables
    int controlMode_ = 2;
    int side_bend_sign_=1;

    double wrist_pos_ = 0.0;
    double shoulder_pos_ = 0.0;
    double dt_ = 0.04; //sampling time for low pass filter

    // Pump augmenter
    void ApplyPumpAugmentation(double &velocity);
    // --- CEAC Ratchet / Pumping Logic ---
    bool was_extending_ = false;       // State: did we just extend?
    bool pumping_block_ = false;   // State: is the directional block active?
    double t_dwell_ = 0.0;             // Timer: time spent in deadzone
    double t_block_ = 0.0;             // Timer: time spent blocking flexion

    // Tuning Parameters (adjust as needed)
    const double kTimeCrit_ = 0.0;    // [s] Max deadzone time to trigger ratchet
    const double kTimeBlock_ = 0.0;   // [s] Duration to block negative velocity

};

#endif // LawCEAC_H
