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
    yaw_torso_reference_ = yaw_torso_;
    roll_forearm_reference_ = roll_forearm_;
    pitch_forearm_reference_ = pitch_forearm_;
    yaw_forearm_reference_ = yaw_forearm_;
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
    if (elbow_mode == ElbowMode::CEAC) LowPassFilter(cutoffFrequencyElbow_forward_bend_, roll_torso_, roll_torso_reference_); //forward bending
    else if (elbow_mode == ElbowMode::CCC) LowPassFilter(0, roll_torso_, roll_torso_reference_);
    else if (elbow_mode == ElbowMode::CECC) LowPassFilter(cutoffFrequencyElbow_forward_bend_, roll_torso_, roll_torso_reference_);

    // Use the first tracker (index 0)
    LowPassFilter(cutoffFrequencyWrist_, yaw_torso_, yaw_torso_reference_); // ?
    LowPassFilter(cutoffFrequencyElbow_side_bend_, pitch_torso_, pitch_torso_reference_); //?
    LowPassFilter(cutoffFrequencyWrist_, roll_forearm_, roll_forearm_reference_); 
    LowPassFilter(cutoffFrequencyWrist_, yaw_forearm_, yaw_forearm_reference_);
    LowPassFilter(cutoffFrequencyWrist_, pitch_forearm_, pitch_forearm_reference_);

    /////////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Elbow control /////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_sidebend = pitch_torso_ - pitch_torso_reference_; // might need a second deadzone for the side bend for the wrist...
    // Apply deadzone for side bend
    if (std::abs(epsilon_sidebend) <= deadzoneElbow_) {
        epsilon_sidebend = 0;
    } else {
        epsilon_sidebend = epsilon_sidebend - copysign(deadzoneElbow_, epsilon_sidebend);
    }

    // Treating forward bend for elbow control
    // Ensure the reference posture does not go beyond the initial posture
    if (roll_torso_reference_ <= initial_roll_torso_reference_) roll_torso_reference_ = (initial_roll_torso_reference_); // CCC for backbend
    if (roll_torso_reference_ >= initial_roll_torso_reference_+40) roll_torso_reference_ = (initial_roll_torso_reference_+40); // CCC for backbend

    double epsilon_forwardbend = roll_torso_ - roll_torso_reference_;
    // Apply deadzone for forward bend
    if (std::abs(epsilon_forwardbend) <= deadzoneElbow_) {
        epsilon_forwardbend = 0;
    } else {
        epsilon_forwardbend = epsilon_forwardbend - copysign(deadzoneElbow_, epsilon_forwardbend);
    }
    // Compute shoulder rotation out of yaw of torso and pitch of forearm (Jacobian part of the control)
    double shoulder_rot_ = shortest_angle_diff(-yaw_torso_, yaw_forearm_); //rotation of the shoulder
    LowPassFilter(cutoffFrequencyWrist_, shoulder_rot_, shoulder_rot_reference_);
    double rotation_factor= std::abs(shoulder_rot_)/90;
    rotation_factor=0;
    if (shoulder_rot_>=0) side_bend_sign_=-1;
    else side_bend_sign_=1;
    if (rotation_factor>1) rotation_factor=1; //max at 90 degree
    // Compute elbow velocity command
    elbowVelocity_ = -controlGain_forward_bend_elbow_ * epsilon_forwardbend * (1-rotation_factor) -  side_bend_sign_*controlGain_side_bend_elbow_*epsilon_sidebend* rotation_factor;
    // Saturate elbow velocity
    if (abs(elbowVelocity_)>max_elbow_vel_)
    {
        elbowVelocity_=copysign(max_elbow_vel_,elbowVelocity_);
    }
    if (elbow_mode==ElbowMode::CEAC) elbow_vel_=elbowVelocity_;
    else if (elbow_mode==ElbowMode::CCC) elbow_vel_=elbowVelocity_;
    else if (elbow_mode==ElbowMode::CECC) elbow_vel_=-elbowVelocity_;


    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////

    double epsilon_wrist = roll_forearm_ - roll_forearm_reference_;
    // Apply deadzone for wrist
    if (std::abs(epsilon_wrist) <= deadzoneWrist_) {
        epsilon_wrist = 0;
    } else {
        epsilon_wrist = epsilon_wrist - copysign(deadzoneWrist_, epsilon_wrist);
    }
    if(wrist_mode==WristMode::STAB) //stabilization of wrist
    {
        wrist_vel_ = -p_prono_stab_ * (wrist_rot_ - roll_forearm_-roll_forearm_reference_stab_);
        // printf("hand roll: %.2f, wrist_rot: %.2f,  ref: %.2f\n", roll_forearm_, wrist_rot_, roll_forearm_reference_stab_);
    }
    else //normal CEAC mode
    {
        wrist_vel_= -0*controlGainWrist_ * epsilon_wrist + controlGain_side_bend_wrist_*epsilon_sidebend * (1-rotation_factor) + side_bend_sign_*controlGain_side_bend_wrist_*epsilon_forwardbend * rotation_factor;
        // printf("hand roll: %.2f (%.2f), hand pitch: %.2f(), hand yaw: %.2f, epsilon sidebend %.2f, rotation_factor: %.2f\n", roll_forearm_, roll_forearm_reference_, pitch_forearm_, yaw_forearm_, epsilon_sidebend,rotation_factor);

    }
    // printf("Torso forward bend (negative forward): %.2f (%.2f),  Torso side bend: %.2f (%.2f), Torso rotation: %.2f (%.2f), rotation_factor: %.2f\n", roll_torso_, roll_torso_reference_, pitch_torso_, pitch_torso_reference_, yaw_torso_, yaw_torso_reference_, rotation_factor);
}


////////////////////////////////////// Control Mode 2 /////////////////////////////////////////////////
/// @brief CCC control mode 2: Elbow control based on roll angle with a single tracker
/// @details This mode controls the elbow based on the roll angle of the tracker in the initial frame.
void LawCEAC::CEAC_control_Mode_3Dof(ElbowMode elbow_mode, WristMode wrist_mode, double &elbow_vel_,double &wrist_vel_,double &flex_vel_)
{   
    // Use the first tracker (index 0)
    if (elbow_mode == ElbowMode::CEAC) LowPassFilter(cutoffFrequencyElbow_forward_bend_, roll_torso_, roll_torso_reference_); //forward bending
    else if (elbow_mode == ElbowMode::CCC) LowPassFilter(0, roll_torso_, roll_torso_reference_);
    else if (elbow_mode == ElbowMode::CECC) LowPassFilter(cutoffFrequencyElbow_forward_bend_, roll_torso_, roll_torso_reference_);

    LowPassFilter(cutoffFrequencyWrist_, yaw_torso_, yaw_torso_reference_); // ?
    LowPassFilter(cutoffFrequencyElbow_side_bend_, pitch_torso_, pitch_torso_reference_); //?
    LowPassFilter(cutoffFrequencyWrist_, roll_forearm_, roll_forearm_reference_); 
    LowPassFilter(cutoffFrequencyWrist_, yaw_forearm_, yaw_forearm_reference_);
    LowPassFilter(cutoffFrequencyWrist_, pitch_forearm_, pitch_forearm_reference_);
  
    /////////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Elbow control /////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_sidebend = pitch_torso_ - pitch_torso_reference_;
    // Apply deadzone for side bend
    if (std::abs(epsilon_sidebend) <= deadzoneElbow_) {
        epsilon_sidebend = 0;
    } else {
        epsilon_sidebend = epsilon_sidebend - copysign(deadzoneElbow_, epsilon_sidebend);
    }

    // Treating forward bend for elbow control
    // Ensure the reference posture does not go beyond the initial posture
    if (roll_torso_reference_ <= initial_roll_torso_reference_) roll_torso_reference_ = initial_roll_torso_reference_; // CCC for backbend
    double epsilon_forwardbend = roll_torso_ - roll_torso_reference_;
    // Apply deadzone for forward bend
    if (std::abs(epsilon_forwardbend) <= deadzoneElbow_) {
        epsilon_forwardbend = 0;
    } else {
        epsilon_forwardbend = epsilon_forwardbend - copysign(deadzoneElbow_, epsilon_forwardbend);
    }
    // Compute shoulder rotation out of yaw of torso and pitch of forearm (Jacobian part of the control)
    double shoulder_rot_ = shortest_angle_diff(yaw_torso_, pitch_forearm_); //rotation of the shoulder
    LowPassFilter(cutoffFrequencyWrist_, shoulder_rot_, shoulder_rot_reference_);
    double rotation_factor= 0;//std::abs(shoulder_rot_)/90;
    if (shoulder_rot_>=0) side_bend_sign_=-1;
    else side_bend_sign_=1;
    if (rotation_factor>1) rotation_factor=1; //max at 90 degree
    // Compute elbow velocity command
    elbowVelocity_ = controlGain_forward_bend_elbow_ * epsilon_forwardbend * (1-rotation_factor) -  side_bend_sign_*controlGain_side_bend_elbow_*epsilon_sidebend* rotation_factor;
    // Saturate elbow velocity
    if (abs(elbowVelocity_)>max_elbow_vel_)
    {
        elbowVelocity_=copysign(max_elbow_vel_,elbowVelocity_);
    }
    if (elbow_mode==ElbowMode::CEAC) elbow_vel_=elbowVelocity_;
    else if (elbow_mode==ElbowMode::CCC) elbow_vel_=elbowVelocity_;
    else if (elbow_mode==ElbowMode::CECC) elbow_vel_=-elbowVelocity_;

    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////

    double epsilon_wrist = roll_forearm_ - roll_forearm_reference_;
    double epsilon_hip_ = 0;//hip_pos_[1] - hip_pos_ref_[1];
    double epsilon_shoulder_rot = shoulder_rot_-shoulder_rot_reference_;

    // Apply deadzone for wrist flexion (VIVE)
    if (std::abs(epsilon_hip_) <= 0.01) {
        epsilon_hip_ = 0;
    } else {
        epsilon_hip_ = epsilon_hip_ - copysign(0.01, epsilon_hip_);
    } 
    // Apply deadzone for wrist flexion (IMU)
    if (std::abs(epsilon_shoulder_rot) <= deadzoneWrist_) {
        epsilon_shoulder_rot = 0;
    } else {
        epsilon_shoulder_rot = epsilon_shoulder_rot - copysign(deadzoneWrist_, epsilon_shoulder_rot);
    } 
    // Apply deadzone for wrist
    if (std::abs(epsilon_wrist) <= deadzoneWrist_) {
        epsilon_wrist = 0;
    } else {
        epsilon_wrist = epsilon_wrist - copysign(deadzoneWrist_, epsilon_wrist);
    }
    if(wrist_mode==WristMode::STAB) //stabilization of wrist
    {
        wrist_vel_ = -p_prono_stab_ * (wrist_rot_ - (roll_forearm_-roll_forearm_reference_stab_));
        flex_vel_ = -p_wrist_flex_stab_ * (wrist_flex_ - (yaw_forearm_-yaw_forearm_ref_stab_))*((90-std::abs(wrist_rot_))/90);
        printf("Flexion vel: %.2f, wrist flexion: %.2f, yaw: %.2f (%.2f)\n",flex_vel_, wrist_flex_, yaw_forearm_, yaw_forearm_ref_stab_);
    }
    else //normal CEAC mode
    {
        wrist_vel_= -controlGainWrist_ * epsilon_wrist;
        flex_vel_ = 600 * epsilon_hip_ * ((90-std::abs(wrist_rot_))/90) + p_wrist_flex_side_ * (std::abs(wrist_rot_)/90) * epsilon_shoulder_rot;
    }
    // printf("Wrist velocity: %.2f, Wrist flexion velocity: %.2f, shoulder rotation: %.2f (%.2f), wrist rotation factor: %.2f\n", wrist_vel_, flex_vel_, shoulder_rot_, shoulder_rot_reference_, (std::abs(wrist_rot_)/90));
    printf("Forearm roll: %.2f (%.2f), Forearm yaw: %.2f (%.2f), Forearm pitch: %.2f (%.2f), Shoulder rotation: %.2f, Rotation factor: %.2f\n", roll_forearm_, roll_forearm_reference_, pitch_forearm_, pitch_forearm_reference_, yaw_forearm_, yaw_forearm_reference_, shoulder_rot_, rotation_factor);
    // printf("Torso forward bend: %.2f (%.2f), Torso side bend: %.2f (%.2f), Elbow velocity: %.2f\n", roll_torso_, roll_torso_reference_, pitch_torso_, pitch_torso_reference_, elbowVelocity_);
}

void LawCEAC::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // double dt = exec_time_ * 1e-6;  // Convert microseconds to seconds if necessary
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = dt_ / (tau + dt_);
    output = alpha * input + (1.0 - alpha) * output;
}

void LawCEAC::ComputeRelativeTransformation(double &x, double &y, double &z)    
{
    // getVIVEData();
    // Create transformation matrices
    Eigen::Isometry3d T_ref = Eigen::Isometry3d::Identity();
    T_ref.linear() = q_ref.normalized().toRotationMatrix();
    T_ref.translation() = t_ref;

    Eigen::Isometry3d T_control = Eigen::Isometry3d::Identity();
    T_control.linear() = q_control.normalized().toRotationMatrix();
    T_control.translation() = t_control;

    // Express control tracker in reference tracker's frame
    Eigen::Isometry3d T_relative = T_ref.inverse() * T_control;
    
    // Extract coordinates in reference frame
    x = T_relative.translation().x();
    y = T_relative.translation().y();
    z = T_relative.translation().z();
}

// void LawCEAC::getVIVEData()
// {
//     // Store last valid data as static to persist between calls
//     static Eigen::Quaterniond last_q_control;
//     static Eigen::Vector3d last_t_control;
//     static Eigen::Quaterniond last_q_ref;
//     static Eigen::Vector3d last_t_ref;

//     if (data_.rigidBodies.size() >= 1) {
//         //// control tracker  
//         // Process primary tracker (index 0)
//         Eigen::Quaterniond new_q_control(
//             data_.rigidBodies[0].qw,
//             data_.rigidBodies[0].qx,
//             data_.rigidBodies[0].qy,
//             data_.rigidBodies[0].qz
//         );
        
//         Eigen::Vector3d new_t_control(
//             data_.rigidBodies[0].x,
//             data_.rigidBodies[0].y,
//             data_.rigidBodies[0].z
//         );

//         // Update primary tracker data
//         q_control = new_q_control.normalized();
//         t_control = new_t_control;
//         last_q_control = q_control;
//         last_t_control = t_control;
//     }
        
//     //// reference tracker
//     // Process secondary tracker if available (index 1)
//     if (data_.rigidBodies.size() > 1) {
//         Eigen::Quaterniond new_q_ref(
//             data_.rigidBodies[1].qw,
//             data_.rigidBodies[1].qx,
//             data_.rigidBodies[1].qy,
//             data_.rigidBodies[1].qz
//         );
        
//         Eigen::Vector3d new_t_ref(
//             data_.rigidBodies[1].x,
//             data_.rigidBodies[1].y,
//             data_.rigidBodies[1].z
//         );

//         q_ref = new_q_ref.normalized();
//         t_ref = new_t_ref;
//         last_q_ref = q_ref;
//         last_t_ref = t_ref;
//     }
// }
void LawCEAC::CEAC_control_Mode_Christophe_2Dof(ElbowMode elbow_mode, WristMode wrist_mode, double &elbow_vel_,double &wrist_vel_)
{   
    if (elbow_mode == ElbowMode::CEAC) LowPassFilter(cutoffFrequencyElbow_forward_bend_, roll_torso_, roll_torso_reference_); //forward bending
    else if (elbow_mode == ElbowMode::CCC) LowPassFilter(0, roll_torso_, roll_torso_reference_);
    else if (elbow_mode == ElbowMode::CECC) LowPassFilter(cutoffFrequencyElbow_forward_bend_, roll_torso_, roll_torso_reference_);

    // Use the first tracker (index 0)
    LowPassFilter(cutoffFrequencyWrist_, yaw_torso_, yaw_torso_reference_); // ?
    LowPassFilter(cutoffFrequencyElbow_side_bend_, pitch_torso_, pitch_torso_reference_); //?
    LowPassFilter(cutoffFrequencyWrist_, roll_forearm_, roll_forearm_reference_); 
    LowPassFilter(cutoffFrequencyWrist_, yaw_forearm_, yaw_forearm_reference_);
    LowPassFilter(cutoffFrequencyWrist_, pitch_forearm_, pitch_forearm_reference_);

    /////////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Elbow control /////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double epsilon_sidebend = pitch_torso_ - pitch_torso_reference_;
    // Apply deadzone for side bend
    if (std::abs(epsilon_sidebend) <= deadzoneElbow_) {
        epsilon_sidebend = 0;
    } else {
        epsilon_sidebend = epsilon_sidebend - copysign(deadzoneElbow_, epsilon_sidebend);
    }

    // Treating forward bend for elbow control
    // Ensure the reference posture does not go beyond the initial posture
    if (roll_torso_reference_ <= initial_roll_torso_reference_-5) roll_torso_reference_ = (initial_roll_torso_reference_-5); // CCC for backbend
    double epsilon_forwardbend = roll_torso_ - roll_torso_reference_;
    // Apply deadzone for forward bend
    if (std::abs(epsilon_forwardbend) <= deadzoneElbow_) {
        epsilon_forwardbend = 0;
    } else {
        epsilon_forwardbend = epsilon_forwardbend - copysign(deadzoneElbow_, epsilon_forwardbend);
    }
    // Compute shoulder rotation out of yaw of torso and pitch of forearm (Jacobian part of the control)
    double shoulder_rot_ = shortest_angle_diff(-yaw_torso_, pitch_forearm_); //rotation of the shoulder
    LowPassFilter(cutoffFrequencyWrist_, shoulder_rot_, shoulder_rot_reference_);
    double rotation_factor= std::abs(shoulder_rot_)/90;
    rotation_factor=0;
    if (shoulder_rot_>=0) side_bend_sign_=-1;
    else side_bend_sign_=1;
    if (rotation_factor>1) rotation_factor=1; //max at 90 degree
    // Compute elbow velocity command
    elbowVelocity_ = controlGain_forward_bend_elbow_ * epsilon_forwardbend * (1-rotation_factor) -  side_bend_sign_*controlGain_side_bend_elbow_*epsilon_sidebend* rotation_factor;
    // Saturate elbow velocity
    if (abs(elbowVelocity_)>max_elbow_vel_)
    {
        elbowVelocity_=copysign(max_elbow_vel_,elbowVelocity_);
    }
    if (elbow_mode==ElbowMode::CEAC) elbow_vel_=elbowVelocity_;
    else if (elbow_mode==ElbowMode::CCC) elbow_vel_=elbowVelocity_;
    else if (elbow_mode==ElbowMode::CECC) elbow_vel_=-elbowVelocity_;


    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////

    double epsilon_wrist = roll_forearm_ - roll_forearm_reference_;
    // Apply deadzone for wrist
    if (std::abs(epsilon_wrist) <= deadzoneWrist_) {
        epsilon_wrist = 0;
    } else {
        epsilon_wrist = epsilon_wrist - copysign(deadzoneWrist_, epsilon_wrist);
    }
    if(wrist_mode==WristMode::STAB) //stabilization of wrist
    {
        wrist_vel_ = -p_prono_stab_ * (wrist_rot_ - (roll_forearm_-roll_forearm_reference_stab_));
    }
    else //normal CEAC mode
    {
        wrist_vel_= -controlGainWrist_ * epsilon_wrist + controlGain_side_bend_wrist_*epsilon_sidebend;
    }
    // printf("Torso forward bend (negative forward): %.2f (%.2f),  Torso side bend: %.2f (%.2f), Torso rotation: %.2f (%.2f), rotation_factor: %.2f\n", roll_torso_, roll_torso_reference_, pitch_torso_, pitch_torso_reference_, yaw_torso_, yaw_torso_reference_, rotation_factor);
    printf("hand roll: %.2f (%.2f), hand pitch: %.2f(), hand yaw: %.2f, epsilon sidebend %.2f, rotation_factor: %.2f\n", roll_forearm_, roll_forearm_reference_, pitch_forearm_, yaw_forearm_, epsilon_sidebend,rotation_factor);
}

// void LawCEAC::get_tracker_pos(int trackerIndex, double(&pos)[3])
// {
//     if (trackerIndex < 0 || trackerIndex >= data_.rigidBodies.size()) {
//         std::cerr << "Invalid tracker index" << std::endl;
//         return;
//     }
//     pos[0] = data_.rigidBodies[trackerIndex].x;
//     pos[1] = data_.rigidBodies[trackerIndex].y;
//     pos[2] = data_.rigidBodies[trackerIndex].z;
//     // printf("Tracker %d position: (%.2f, %.2f, %.2f)\n", trackerIndex, pos[0], pos[1], pos[2]);
// }