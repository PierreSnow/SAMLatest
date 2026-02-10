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

bool LawCEAC::InitReferencePositions()
{
    roll_torso_reference_ = roll_torso_;
    pitch_torso_reference_ = pitch_torso_;
    roll_forearm_reference_ = roll_forearm_;
    initial_roll_torso_reference_ = roll_torso_reference_;
    return true;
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
    // Use the first tracker (index 0)
    LowPassFilter(cutoffFrequency_forward_bend_, roll_torso_, roll_torso_reference_);
    LowPassFilter(cutoffFrequency_lateral_bend_, pitch_torso_, pitch_torso_reference_); 
    LowPassFilter(cutoffFrequency_forearm_, yaw_torso_, yaw_torso_reference_);
    LowPassFilter(cutoffFrequency_forearm_, roll_forearm_, roll_forearm_reference_); 
    /////////////////////////////////////////////////////////////////////////////
    //////////////////////////// Shoulder control ///////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_torso_rotation_simple = yaw_torso_ - yaw_torso_reference_; // simple rotation of the torso not taking into account hip rotation
    if (std::abs(epsilon_torso_rotation_simple) <= deadzone_torso_rotation_shoulder_) {
        epsilon_torso_rotation_simple = 0;
    } else {
        epsilon_torso_rotation_simple = epsilon_torso_rotation_simple - copysign(deadzone_torso_rotation_shoulder_, epsilon_torso_rotation_simple);
    }
    shoulder_vel_ = controlGain_torso_rotation_shoulder_ * epsilon_torso_rotation_simple; //possible adding of human shoulder rotation as an input
    /////////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Elbow control /////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_sidebend = pitch_torso_ - pitch_torso_reference_; // might need a second deadzone for the side bend for the wrist...
    // Apply deadzone for side bend
    double epsilon_sidebend_elbow_=epsilon_sidebend;
    if (std::abs(epsilon_sidebend) <= deadzone_side_bend_elbow_) {
        epsilon_sidebend_elbow_ = 0;
    } else {
        epsilon_sidebend_elbow_ = epsilon_sidebend - copysign(deadzone_side_bend_elbow_, epsilon_sidebend);
    }

    // Treating forward bend for elbow control
    // Ensure the reference posture does not go beyond the initial posture
    if (roll_torso_reference_ <= initial_roll_torso_reference_-3) roll_torso_reference_ = (initial_roll_torso_reference_-3); // CCC for backbend
    if (roll_torso_reference_ >= initial_roll_torso_reference_+30) roll_torso_reference_ = (initial_roll_torso_reference_+30); // CCC for extreme forward bend

    double epsilon_forwardbend = roll_torso_ - roll_torso_reference_;
    // Apply deadzone for forward bend
    if (std::abs(epsilon_forwardbend) <= deadzone_forward_bend_elbow_) {
        epsilon_forwardbend = 0;
    } else {
        epsilon_forwardbend = epsilon_forwardbend - copysign(deadzone_forward_bend_elbow_, epsilon_forwardbend);
    }
    // Compute shoulder rotation out of yaw of torso and pitch of forearm (Jacobian part of the control)
    double shoulder_rot_ = shortest_angle_diff(-yaw_torso_, yaw_forearm_); //rotation of the shoulder
    // printf("Shoulder rotation: %.1f (torso yaw: %.1f, forearm yaw: %.1f)\n", shoulder_rot_, -yaw_torso_, yaw_forearm_);
    // Compute elbow velocity command
    elbowVelocity_ = controlGain_forward_bend_elbow_ * epsilon_forwardbend;

    ApplyPumpAugmentation(elbowVelocity_);

    // Saturate elbow velocity
    if (abs(elbowVelocity_)>=max_elbow_vel_)
    {
        elbowVelocity_=copysign(max_elbow_vel_,elbowVelocity_);
    }
    elbow_vel_=elbowVelocity_;

    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////
    // if (std::abs(roll_forearm_-prev_roll_forearm_) > 20) { roll_forearm_=prev_roll_forearm_; printf("\nATTENTION!! Jump detected in roll_forearm_! Value ignored\n\n"); } // to avoid jumps due to magnetic disturbances
    prev_roll_forearm_ = roll_forearm_;

    double epsilon_wrist = roll_forearm_ - roll_forearm_reference_;
    double epsilon_sidebend_wrist_=epsilon_sidebend;
    // Apply deadzone for wrist
    if (std::abs(epsilon_wrist) <= deadzone_forearm_wrist_) {
        epsilon_wrist = 0;
    } else {
        epsilon_wrist = epsilon_wrist - copysign(deadzone_forearm_wrist_, epsilon_wrist);
    }
    if (std::abs(epsilon_sidebend) <= deadzone_side_bend_wrist_) {
        epsilon_sidebend_wrist_ = 0;
    } else {
        epsilon_sidebend_wrist_ = epsilon_sidebend - copysign(deadzone_side_bend_wrist_, epsilon_sidebend);
    }
    if(wrist_mode==WristMode::STAB) //stabilization of wrist
    {
        wrist_vel_ = 0;//-p_prono_stab_ * (wrist_rot_ - roll_forearm_-roll_forearm_reference_stab_);
        // printf("hand roll: %.2f, wrist_rot: %.2f,  ref: %.2f\n", roll_forearm_, wrist_rot_, roll_forearm_reference_stab_);
    }
    else //normal CEAC mode
    {
        wrist_vel_= 0 * controlGain_forearm_wrist_ * epsilon_wrist - controlGain_side_bend_wrist_*epsilon_sidebend_wrist_*0;
        // printf("hand roll: %.2f (%.2f), hand pitch: %.2f(), hand yaw: %.2f, epsilon sidebend %.2f, rotation_factor: %.2f\n", roll_forearm_, roll_forearm_reference_, pitch_forearm_, yaw_forearm_, epsilon_sidebend,rotation_factor);
    }
    // printf("Torso forward bend: %.1f (%.1f) => elbow_vel: %.1f,  Torso side bend: %.1f (%.1f) => wrist_vel: %.1f\n", roll_torso_, roll_torso_reference_, elbow_vel_, pitch_torso_, pitch_torso_reference_, elbow_vel_);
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