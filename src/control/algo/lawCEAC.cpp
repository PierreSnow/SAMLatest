#include "lawCEAC.h"
#include "utils/log/log.h"
#include <eigen3/Eigen/Geometry>
#include <math.h>

LawCEAC::LawCEAC()
{
}

LawCEAC::~LawCEAC()
{
}


////////////////////////////////////////////////////////////////////////////////
////////////////////////////// Control Modes ///////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

////////////////////////////////////// Control Mode 1 /////////////////////////////////////////////////
/// @brief CCC control mode 1: Elbow control based on roll angle and sideways bending based on rotation of the shoulder. 
/// @details This mode controls the elbow based on the roll angle of the tracker in the initial frame.
/// @note This control mode works also with a walking subject).

void LawCEAC::CEAC_control_Mode_3Dof(ElbowMode elbow_mode, WristMode wrist_mode,double &shoulder_vel_, double &elbow_vel_, double &wrist_vel_)
{   
    double shoulder_rot_ = 0;//(-yaw_torso_+yaw_humerus_)*(M_PI/180); 
    // cutoffFrequency_forward_bend_= cutoffFrequency_forward_bend_functional_ + (cutoffFrequency_forward_bend_compensatory_ - cutoffFrequency_forward_bend_functional_)*pow(sin(shoulder_rot_),2);
    // cutoffFrequency_lateral_bend_= 0.05;//cutoffFrequency_lateral_bend_compensatory_ + (cutoffFrequency_lateral_bend_functional_ - cutoffFrequency_lateral_bend_compensatory_)*pow(sin(shoulder_rot_),2);
    // Use the first tracker (index 0)
    if(abs(elbowVelocity_)>60) LowPassFilter(0, roll_torso_, roll_torso_reference_);
    else LowPassFilter(cutoffFrequency_forward_bend_, roll_torso_, roll_torso_reference_);

    LowPassFilter(cutoffFrequency_forward_bend_, roll_torso_, roll_torso_reference_);
    LowPassFilter(cutoffFrequency_lateral_bend_, pitch_torso_, pitch_torso_reference_); 
    LowPassFilter(cutoffFrequency_torso_rotation_shoulder_, yaw_torso_, yaw_torso_reference_);
    LowPassFilter(cutoffFrequency_humerus_rotation_shoulder_, yaw_humerus_, yaw_humerus_reference_);
    LowPassFilter(cutoffFrequency_forearm_, roll_forearm_, roll_forearm_reference_); 
    /////////////////////////////////////////////////////////////////////////////
    //////////////////////////// Shoulder control ///////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_torso_rotation_simple = yaw_torso_ - yaw_torso_reference_; // simple rotation of the torso not taking into account hip rotation
    epsilon_torso_rotation_simple = ApplyDeadzone(epsilon_torso_rotation_simple, deadzone_torso_rotation_shoulder_);
    double epsilon_humerus_rotation = yaw_humerus_ - yaw_humerus_reference_;
    epsilon_humerus_rotation = ApplyDeadzone(epsilon_humerus_rotation, deadzone_humerus_rotation_shoulder_);
    
    shoulder_vel_ = controlGain_torso_rotation_shoulder_ * epsilon_torso_rotation_simple + controlGain_humerus_rotation_shoulder_ * epsilon_humerus_rotation; //possible adding of human shoulder rotation as an input
    shoulder_vel_ = ApplySaturationAbs(shoulder_vel_, max_shoulder_vel_);
    /////////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Elbow control /////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_sidebend = pitch_torso_ - pitch_torso_reference_; // might need a second deadzone for the side bend for the wrist...
    // Apply deadzone for side bend
    epsilon_sidebend = ApplyDeadzone(epsilon_sidebend, deadzone_side_bend_elbow_);

    // Treating forward bend for elbow control
    // Ensure the reference posture does not go beyond the initial posture
    if (roll_torso_reference_ <= initial_roll_torso_reference_-6) roll_torso_reference_ = (initial_roll_torso_reference_-6); // CCC for backbend
    if (roll_torso_reference_ >= initial_roll_torso_reference_+30) roll_torso_reference_ = (initial_roll_torso_reference_+30); // CCC for extreme forward bend

    double epsilon_forwardbend = roll_torso_ - roll_torso_reference_;
    // Apply deadzone for forward bend
    epsilon_forwardbend = ApplyDeadzone(epsilon_forwardbend, deadzone_forward_bend_elbow_);
    // Compute shoulder rotation out of yaw of torso and pitch of forearm (Jacobian part of the control)
    // printf("Shoulder rotation: %.1f, cos(shr)= %.1f, sin(shr)= %.1f\n",shoulder_rot_*(180/M_PI), cos(shoulder_rot_), sin(shoulder_rot_));
    // printf("Shoulder rotation: %.1f (torso yaw: %.1f, forearm yaw: %.1f)\n", shoulder_rot_, -yaw_torso_, yaw_forearm_);
    // Compute elbow velocity command
    // SIMPLE: elbowVelocity_ = controlGain_forward_bend_elbow_ * epsilon_forwardbend;
    // PROBEM HERE: Torso torsion is ignored... it has to be taken into account in kind of a negative way...
    elbowVelocity_ = controlGain_forward_bend_elbow_ * epsilon_forwardbend * cos(shoulder_rot_) - controlGain_side_bend_elbow_ * epsilon_sidebend*sin(shoulder_rot_);
    // ApplyPumpAugmentation(elbowVelocity_);
    // Saturate elbow velocity
    elbowVelocity_ = ApplySaturationAbs(elbowVelocity_, max_elbow_vel_);
    elbow_vel_=elbowVelocity_;

    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////
    // if (std::abs(roll_forearm_-prev_roll_forearm_) > 20) { roll_forearm_=prev_roll_forearm_; printf("\nATTENTION!! Jump detected in roll_forearm_! Value ignored\n\n"); } // to avoid jumps due to magnetic disturbances
    prev_roll_forearm_ = roll_forearm_;
    // printf("forearm roll: %.1f (%.1f), pitch: %.1f, yaw: %.1f\n", roll_forearm_, roll_forearm_reference_, pitch_forearm_, yaw_forearm_);
    double epsilon_wrist = roll_forearm_ - roll_forearm_reference_;
    // Apply deadzone for wrist
    epsilon_wrist = ApplyDeadzone(epsilon_wrist, deadzone_forearm_wrist_);
    // epsilon_sidebend = ApplyDeadzone(epsilon_sidebend, deadzone_side_bend_wrist_);
    if(wrist_mode==WristMode::STAB) //stabilization of wrist
    {
        wrist_vel_ = 0;//-p_prono_stab_ * (wrist_rot_ - roll_forearm_-roll_forearm_reference_stab_);
    }
    else //normal CEAC mode
    {
        // simple:
        // wrist_vel_= 0 * controlGain_forearm_wrist_ * epsilon_wrist;
        // wrist_vel_= 0 * controlGain_forearm_wrist_ * epsilon_wrist * - controlGain_side_bend_wrist_*epsilon_sidebend*cos(shoulder_rot_)+controlGain_side_bend_wrist_*epsilon_forwardbend*sin(shoulder_rot_);
        wrist_vel_= epsilon_sidebend*controlGain_side_bend_wrist_+0 * controlGain_forearm_wrist_ * epsilon_wrist;
    }
    // Saturate wrist velocity
    wrist_vel_ = ApplySaturationAbs(wrist_vel_, max_wrist_vel_);
}

void LawCEAC::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = dt_ / (tau + dt_);
    output = alpha * input + (1.0 - alpha) * output;
}

void LawCEAC::ApplyPumpAugmentation(double &velocity)
{
    // 1. Extending: Reset everything
    if (velocity > 0) {
        was_extending_ = true;
        pumping_block_ = false;
        t_dwell_ = 0.0;
        t_block_ = 0.0;
    } 
    // 2. Stopped (Deadzone): Count how long we wait here
    else if (velocity == 0) {
        if (was_extending_) {
            t_dwell_ += dt_;
        }
    } 
    // 3. Flexing (velocity < 0)
    else { 
        // --- TRIGGER LOGIC ---
        // Only start a NEW block if:
        // A) We aren't already blocking (!pumping_block_)
        // B) We came from an extension (was_extending_)
        // C) We reversed quickly (t_dwell_ < kTimeCrit_)
        if (!pumping_block_ && was_extending_ && t_dwell_ < kTimeCrit_) {
            pumping_block_ = true;
            t_block_ = 0.0; // Reset timer ONLY once at the start
        }

        // --- BLOCKING LOGIC ---
        if (pumping_block_) {
            velocity = 0.0; // Block the negative velocity
            t_block_ += dt_; // Count up

            // Check if it's time to release the block
            if (t_block_ >= kTimeBlock_) {
                pumping_block_ = false;
                was_extending_ = false; // Reset sequence, user must extend again to pump
            }
        } else {
            // Normal flexion behavior (e.g., reaching back slowly)
            // We just let the negative velocity pass through.
            was_extending_ = false; 
        }
    }
}
// TODO: APPLY OVEREXTENSION CANCELLATION
