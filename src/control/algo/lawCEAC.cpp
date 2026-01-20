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

void LawCEAC::CEAC_control_Mode_2Dof(ElbowMode elbow_mode, WristMode wrist_mode, double &elbow_vel_,double &wrist_vel_)
{   
    // Use the first tracker (index 0)
    LowPassFilter(cutoffFrequency_forward_bend_, roll_torso_, roll_torso_reference_);
    LowPassFilter(cutoffFrequency_lateral_bend_, pitch_torso_, pitch_torso_reference_); 
    LowPassFilter(cutoffFrequency_forearm_, roll_forearm_, roll_forearm_reference_); 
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
    printf("Shoulder rotation: %.1f (torso yaw: %.1f, forearm yaw: %.1f)\n", shoulder_rot_, -yaw_torso_, yaw_forearm_);
    // Compute elbow velocity command
    elbowVelocity_ = controlGain_forward_bend_elbow_ * epsilon_forwardbend;
    // Saturate elbow velocity
    if (abs(elbowVelocity_)>=max_elbow_vel_)
    {
        elbowVelocity_=copysign(max_elbow_vel_,elbowVelocity_);
    }
    elbow_vel_=elbowVelocity_;

    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////
    if (std::abs(roll_forearm_-prev_roll_forearm_) > 20) { roll_forearm_=prev_roll_forearm_; printf("\nATTENTION!! Jump detected in roll_forearm_! Value ignored\n\n"); } // to avoid jumps due to magnetic disturbances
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
        wrist_vel_= controlGain_forearm_wrist_ * epsilon_wrist - controlGain_side_bend_wrist_*epsilon_sidebend_wrist_;
        // printf("hand roll: %.2f (%.2f), hand pitch: %.2f(), hand yaw: %.2f, epsilon sidebend %.2f, rotation_factor: %.2f\n", roll_forearm_, roll_forearm_reference_, pitch_forearm_, yaw_forearm_, epsilon_sidebend,rotation_factor);
    }
    // printf("Torso forward bend (negative forward): %.2f (%.2f),  Torso side bend: %.2f (%.2f), Torso rotation: %.2f (%.2f), rotation_factor: %.2f\n", roll_torso_, roll_torso_reference_, pitch_torso_, pitch_torso_reference_, yaw_torso_, yaw_torso_reference_, rotation_factor);
}

void LawCEAC::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = dt_ / (tau + dt_);
    output = alpha * input + (1.0 - alpha) * output;
}