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
        std::cout << std::setw(35) << std::left << "Forward Bend Gain [g1]:" 
              << std::setw(8) << std::right << controlGain_forward_bend_elbow_ 
              << " | f_c [f1]: " << std::setw(6) << cutoffFrequency_forward_bend_ 
              << " | Deadzone [d1]: " << std::setw(4) << deadzone_forward_bend_elbow_ << std::endl;
        std::cout << std::setw(35) << std::left << "Side Bend Gain [g2]:" 
              << std::setw(8) << std::right << controlGain_side_bend_elbow_ << std::endl;
        
        std::cout << std::endl;
        std::cout << "WRIST:" << std::endl;
        std::cout << std::setw(35) << std::left << "Side Bend Gain [g3]:" 
              << std::setw(8) << std::right << controlGain_side_bend_wrist_ 
              << " | f_c [f2]: " << std::setw(6) << cutoffFrequency_lateral_bend_ 
              << " | Deadzone [d3]: " << std::setw(4) << deadzone_side_bend_wrist_ << std::endl;
        std::cout << std::setw(35) << std::left << "Forearm Rotation Gain [g4]:" 
              << std::setw(8) << std::right << controlGain_forearm_wrist_ 
              << " | f_c [f3]: " << std::setw(6) << cutoffFrequency_forearm_ 
              << " | Deadzone [d2]: " << std::setw(4) << deadzone_forearm_wrist_ << std::endl;
        
        std::cout << std::endl;
        std::cout << "SHOULDER:" << std::endl;
        std::cout << std::setw(35) << std::left << "Torso Rotation Gain [g5]:" 
              << std::setw(8) << std::right << controlGain_torso_rotation_shoulder_ 
              << " | f_c [f4]: " << std::setw(6) << cutoffFrequency_torso_rotation_shoulder_ 
              << " | Deadzone [d4]: " << std::setw(4) << deadzone_torso_rotation_shoulder_ << std::endl;
        std::cout << std::setw(35) << std::left << "Humerus Rotation Gain [g6]:" 
              << std::setw(8) << std::right << controlGain_humerus_rotation_shoulder_ 
              << " | f_c [f5]: " << std::setw(6) << cutoffFrequency_humerus_rotation_shoulder_ 
              << " | Deadzone [d5]: " << std::setw(4) << deadzone_humerus_rotation_shoulder_ << std::endl;
    }
    void setExecTime(double exec_time) { dt_ = exec_time; }
    
    void updateWristPosition(double wrist_rot) { wrist_pos_ = wrist_rot; }
    void updateShoulderPosition(double shoulder_rot) {shoulder_pos_ = shoulder_rot; }
    
    void set_TorsoOrientation(double roll, double pitch, double yaw) { roll_torso_ = roll; pitch_torso_ = pitch; yaw_torso_ = yaw; }
    void set_HumerusOrientation(double roll, double pitch, double yaw) { roll_humerus_ = roll; pitch_humerus_ = pitch; yaw_humerus_ = yaw; }
    void set_ForearmOrientation(double roll, double pitch, double yaw) { roll_forearm_ = roll; pitch_forearm_ = pitch; yaw_forearm_ = yaw; }
    
    void SetInitialTorsoOrientation(double roll, double pitch, double yaw) {roll_torso_reference_ = roll, pitch_torso_reference_ = pitch, yaw_torso_reference_=yaw, initial_roll_torso_reference_ = roll;}
    void SetInitialForearmOrientation(double roll, double pitch, double yaw) {roll_forearm_reference_ = roll, pitch_forearm_reference_ = pitch, yaw_forearm_reference_=yaw;}
    void SetInitialHumerusOrientation(double roll, double pitch, double yaw) {roll_humerus_reference_ = roll, pitch_humerus_reference_ = pitch, yaw_humerus_reference_=yaw;}
    
    void setControlMode(int mode) { controlMode_ = mode; }
    void setMaxElbowVel(double maxvel) { max_elbow_vel_ = maxvel;}
    void setMaxWristVel(double maxvel) { /*max_wrist_vel_ = maxvel;*/}

    void CEAC_control_Mode_3Dof(ElbowMode elbow_mode_, WristMode wrist_mode_, double &shoulder_vel_, double &elbow_vel_, double &wrist_vel_);

    void setSamplingTime(double dt) { dt_ = dt; }

    // Getter functions for control parameters
    double getControlGainForwardBendElbow() const { return controlGain_forward_bend_elbow_; }
    double getControlGainSideBendElbow() const { return controlGain_side_bend_elbow_; }
    double getControlGainSideBendWrist() const { return controlGain_side_bend_wrist_; }
    double getControlGainForearmWrist() const { return controlGain_forearm_wrist_; }


    double getDeadzoneForwardBendElbow() const { return deadzone_forward_bend_elbow_; }
    double getDeadzoneSideBendElbow() const { return deadzone_side_bend_elbow_; }
    double getDeadzoneForearmWrist() const { return deadzone_forearm_wrist_; }
    double getDeadzoneSideBendWrist() const { return deadzone_side_bend_wrist_; }

    double getCutoffFrequencyForwardBend() const { return cutoffFrequency_forward_bend_; }
    double getCutoffFrequencyLateralBend() const { return cutoffFrequency_lateral_bend_; }
    double getCutoffFrequencyForearm() const { return cutoffFrequency_forearm_; }
    double getCutoffFrequencyHumerusRotationShoulder() const { return cutoffFrequency_humerus_rotation_shoulder_; }
    // Setter functions for control parameters
    void setControlGainForwardBendElbow(double gain) { controlGain_forward_bend_elbow_ = gain; }
    void setControlGainSideBendElbow(double gain) { controlGain_side_bend_elbow_ = gain; }
    void setControlGainSideBendWrist(double gain) { controlGain_side_bend_wrist_ = gain; }
    void setControlGainForearmWrist(double gain) { controlGain_forearm_wrist_ = gain; }
    void setControlGainShoulder(double gain) { controlGain_torso_rotation_shoulder_ = gain; }
    void setControlGainHumerusRotationShoulder(double gain) { controlGain_humerus_rotation_shoulder_ = gain; }

    void setDeadzoneForwardBendElbow(double deadzone) { deadzone_forward_bend_elbow_ = deadzone; }
    void setDeadzoneSideBendElbow(double deadzone) { deadzone_side_bend_elbow_ = deadzone; }
    void setDeadzoneForearmWrist(double deadzone) { deadzone_forearm_wrist_ = deadzone; }
    void setDeadzoneForwardBendWrist(double deadzone) { deadzone_forward_bend_wrist_ = deadzone; }
    void setDeadzoneSideBendWrist(double deadzone) { deadzone_side_bend_wrist_ = deadzone; }
    void setDeadzoneShoulderTorso(double deadzone) { deadzone_torso_rotation_shoulder_ = deadzone; }
    void setDeadzoneHumerusRotationShoulder(double deadzone) { deadzone_humerus_rotation_shoulder_ = deadzone; }

    void setCutoffFrequencyForwardBend(double frequency) { cutoffFrequency_forward_bend_ = frequency; }
    void setCutoffFrequencyLateralBend(double frequency) { cutoffFrequency_lateral_bend_ = frequency; }
    void setCutoffFrequencyForearm(double frequency) { cutoffFrequency_forearm_ = frequency; }
    void setCutoffFrequencyShoulderTorso(double frequency) { cutoffFrequency_torso_rotation_shoulder_ = frequency; }
    void setCutoffFrequencyHumerusRotationShoulder(double frequency) { cutoffFrequency_humerus_rotation_shoulder_ = frequency; }

    double getRollTorsoReference() const { return roll_torso_reference_; }
    double getPitchTorsoReference() const { return pitch_torso_reference_; }
    double getRollForearmReference() const { return roll_forearm_reference_; }
    double getPitchForearmReference() const { return pitch_forearm_reference_; }
    double getYawForearmReference() const { return yaw_forearm_reference_; }
    double getInitialRollTorsoReference() const { return initial_roll_torso_reference_; }
    double getShoulderRotReference() const { return shoulder_rot_reference_; }

    void resetReferences() {
        roll_torso_reference_ = roll_torso_;
        pitch_torso_reference_ = pitch_torso_;
        yaw_torso_reference_ = yaw_torso_;
        roll_forearm_reference_ = roll_forearm_;
        pitch_forearm_reference_ = pitch_forearm_;
        yaw_forearm_reference_ = yaw_forearm_;
        roll_humerus_reference_ = roll_humerus_;
        pitch_humerus_reference_ = pitch_humerus_;
        yaw_humerus_reference_ = yaw_humerus_;
    }
    void resetInitialReferences() {
        initial_roll_torso_reference_ = roll_torso_;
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
    double shortest_angle_diff(double angle1, double angle2)
    {
        // angle 1 = torso
        // angle 2 = forearm
        double diff = angle2 - angle1;
        while (diff <= -180.0) diff += 360.0;
        while (diff >= 180.0) diff -= 360.0;
        return diff;
    }
    // torso
    double roll_torso_ = 0.0;
    double roll_torso_reference_ = 0.0;
    double pitch_torso_=0.0;
    double pitch_torso_reference_=0.0;
    double yaw_torso_ = 0.0;
    double yaw_torso_reference_ = 0.0;
    // forearm
    double roll_forearm_ = 0.0;
    double roll_forearm_reference_ = 0.0;
    double initial_roll_torso_reference_ = 0.0;
    double prev_roll_forearm_ = 0.0;
    double yaw_forearm_ = 0.0;
    double yaw_forearm_reference_ = 0.0;
    double shoulder_rot_reference_ = 0.0;
    // humerus
    double roll_humerus_ = 0.0;
    double roll_humerus_reference_ = 0.0;
    double pitch_humerus_=0.0;
    double pitch_humerus_reference_=0.0;
    double yaw_humerus_ = 0.0;
    double yaw_humerus_reference_ = 0.0;

    // Not used for now

    double pitch_forearm_= 0.0;
    double pitch_forearm_reference_=0.0;

    //// CONTROL PARAMETERS ////
    // GAINS (lambda)
    double controlGain_forward_bend_elbow_ = 1;
    double controlGain_side_bend_elbow_ = 0.4;
    double controlGain_side_bend_wrist_ = 3.5;
    double controlGain_forearm_wrist_ = 3.0;
    double controlGain_torso_rotation_shoulder_ = 2.0;
    double controlGain_humerus_rotation_shoulder_ = 4.0;
    // DEADZONES (zeta)
    double deadzone_forward_bend_elbow_ = 2;
    double deadzone_side_bend_elbow_ = 2;
    double deadzone_forearm_wrist_ = 2;
    double deadzone_forward_bend_wrist_ = 2;
    double deadzone_side_bend_wrist_ = 1;
    double deadzone_torso_rotation_shoulder_ = 10;
    double deadzone_humerus_rotation_shoulder_ = 3;

    // CUT OFF FREQUENCIES (f_c)
    double cutoffFrequency_forward_bend_ = 0.1; //functional/synergy => should be shoulder_rot dependend
    double cutoffFrequency_forward_bend_functional_ = 0.1; //functional/synergy => should be shoulder_rot dependend
    double cutoffFrequency_forward_bend_compensatory_ = 0.05; //functional/synergy => should be shoulder_rot dependend

    double cutoffFrequency_lateral_bend_ = 0.05; //compensatory => should be shoulder_rot dependend
    double cutoffFrequency_lateral_bend_functional_ = 0.07; //functional/synergy => should be shoulder_rot dependend
    double cutoffFrequency_lateral_bend_compensatory_ = 0.05; //functional/synergy => should be shoulder_rot dependend

    double cutoffFrequency_forearm_ = 0.1;  //functional/synergy
    double cutoffFrequency_torso_rotation_ = 0.03; //compensatory
    double cutoffFrequency_torso_rotation_shoulder_ = 0.03; //functional/synergy ??
    double cutoffFrequency_humerus_rotation_shoulder_ = 0.2;

    // Elbow variables
    double elbow_pos_ = 0;
    // Velocity variables
    double elbowVelocity_ = 0;
    double max_elbow_vel_ = 100.0;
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
