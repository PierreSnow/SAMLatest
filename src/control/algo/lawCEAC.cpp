#include "lawCEAC.h"
#include "utils/log/log.h"
#include <eigen3/Eigen/Geometry>
#include <math.h>

void ExtractEulerFromQuat(const double q[4], const std::string& sequence, double angles[3]);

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
    ComputeAnatomicalRotations();
    printQuaternionsAndAnatomicalAngles();
    ///////////////// REFERENCE FRAMES AND TRANSFORMATIONS ////////////////////////
    /////// torso vector implementation ///////////
    // parallel component that drives the elbow flexion/extension
    double parallel_component = cos(shoulder_rot_) * pitch_torso_ + sin(shoulder_rot_)*roll_torso_;
    // orthogonal component that drives the wrist rotation
    double orthogonal_component = -sin(shoulder_rot_) * pitch_torso_ + cos(shoulder_rot_)*roll_torso_;
    // fc for the parallel component depending on the shoulder rotation to switch between a compensatory and a more functional interpretation of the trunk bending
    double fc_torso_parallel_ = fc_torso_parallel_func_+ (fc_torso_parallel_comp_-fc_torso_parallel_func_)*sin(shoulder_rot_)*sin(shoulder_rot_); // making the cut off frequency for the parallel component depend on the shoulder rotation to have a more responsive control when the shoulder is more rotated (more forward bend)
    // printf("Parallel component: %.1f, Orthogonal component: %.1f\n   ", parallel_component, orthogonal_component);
    
    // Applying low-pass filters to the inputs to obtain the references
    LowPassFilter(fc_torso_parallel_, parallel_component, parallel_component_ref_);
    // if ((parallel_component_ref_ < initial_roll_torso_ref_-8) && (shoulder_rot_<0.2)) parallel_component_ref_ = (initial_roll_torso_ref_-8);
    LowPassFilter(fc_torso_orthoghonal_, orthogonal_component, orthogonal_component_ref_); 
    LowPassFilter(fc_torso_rotation_, yaw_torso_, yaw_torso_ref_);
    LowPassFilter(fc_humerus_rotation_, yaw_humerus_, yaw_humerus_ref_);
    LowPassFilter(fc_forearm_, roll_forearm_, roll_forearm_ref_); 
    // printf("Roll forearm: %.1f (%.1f) \n", roll_forearm_, roll_forearm_ref_);
    /////////////////////////////////////////////////////////////////////////////s
    //////////////////////////// Shoulder control ///////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double e_torso_torsion_ = yaw_torso_ - yaw_torso_ref_;
    double e_humerus_rotation = yaw_humerus_ - yaw_humerus_ref_;
    e_humerus_rotation = ApplyDeadzone(e_humerus_rotation, deadzone_humerus_rotation_);
    
    shoulder_vel_ = controlGain_torso_rotation_shoulder_ * e_torso_torsion_ + controlGain_humerus_rotation_shoulder_ * e_humerus_rotation; //possible adding of human shoulder rotation as an input
    shoulder_vel_ = ApplySaturationAbs(shoulder_vel_, max_shoulder_vel_);
    shoulder_velocity_ = shoulder_vel_;
    /////////////////////////////////////////////////////////////////////////////
    ///////////////////////////// Elbow control /////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////
    double e_parallel_torso_ = parallel_component - parallel_component_ref_;
    e_parallel_torso_ = ApplyDeadzone(e_parallel_torso_, deadzone_torso_parallel_);
    
    // printf("Shoulder rotation: %.1f, cos(shr)= %.1f, sin(shr)= %.1f\n",shoulder_rot_*(180/M_PI), cos(shoulder_rot_), sin(shoulder_rot_));
    // printf("Shoulder rotation: %.1f (torso yaw: %.1f, forearm yaw: %.1f)\n", shoulder_rot_, -yaw_torso_, yaw_forearm_);
    // Compute elbow velocity command
    // SIMPLE: elbowVelocity_ = controlGain_torso_elbow_ * e_forwardbend;
    // PROBEM HERE: Torso torsion is ignored... it has to be taken into account in kind of a negative way...
    elbowVelocity_ = controlGain_torso_elbow_ * e_parallel_torso_;
    // ApplyPumpAugmentation(elbowVelocity_);
    // Saturate elbow velocity
    elbowVelocity_ = ApplySaturationAbs(elbowVelocity_, max_elbow_vel_);
    elbow_vel_=elbowVelocity_;

    //////////////////////////////////////////////////////////////////////////////
    ///////////////////////// Wrist control //////////////////////////////////////
    //////////////////////////////////////////////////////////////////////////////
    // if (std::abs(roll_forearm_-prev_roll_forearm_) > 20) { roll_forearm_=prev_roll_forearm_; printf("\nATTENTION!! Jump detected in roll_forearm_! Value ignored\n\n"); } // to avoid jumps due to magnetic disturbances
    // prev_roll_forearm_ = roll_forearm_;
    double e_wrist = roll_forearm_ - roll_forearm_ref_;
    double e_orthogonal_= orthogonal_component - orthogonal_component_ref_;
    // Apply deadzone for wrist
    e_wrist = ApplyDeadzone(e_wrist, deadzone_forearm_);
    e_orthogonal_ = ApplyDeadzone(e_orthogonal_, deadzone_torso_orthoghonal_);
    if(wrist_mode==WristMode::STAB) //stabilization of wrist
    {
        wrist_vel_ = 0;//-p_prono_stab_ * (wrist_rot_ - roll_forearm_-roll_forearm_ref_stab_);
    }
    else //normal CEAC mode
    {
        wrist_vel_= - controlGain_torso_wrist_*e_orthogonal_; // 0 * controlGain_forearm_wrist_ * e_wrist *
    }
    // Saturate wrist velocity
    wrist_vel_ = ApplySaturationAbs(wrist_vel_, max_wrist_vel_);
    wrist_velocity_=wrist_vel_;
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

    // // 1. Extending: Reset everything
    // if (velocity > 0) {
    //     was_extending_ = true;
    //     pumping_block_ = false;
    //     t_dwell_ = 0.0;
    //     t_block_ = 0.0;
    // } 
    // // 2. Stopped (Deadzone): Count how long we wait here
    // else if (velocity == 0) {
    //     if (was_extending_) {
    //         t_dwell_ += dt_;
    //     }
    // } 
    // // 3. Flexing (velocity < 0)
    // else { 
    //     // --- TRIGGER LOGIC ---
    //     // Only start a NEW block if:
    //     // A) We aren't already blocking (!pumping_block_)
    //     // B) We came from an extension (was_extending_)
    //     // C) We reversed quickly (t_dwell_ < kTimeCrit_)
    //     if (!pumping_block_ && was_extending_ && t_dwell_ < kTimeCrit_) {
    //         pumping_block_ = true;
    //         t_block_ = 0.0; // Reset timer ONLY once at the start
    //     }

    //     // --- BLOCKING LOGIC ---
    //     if (pumping_block_) {
    //         velocity = 0.0; // Block the negative velocity
    //         t_block_ += dt_; // Count up

    //         // Check if it's time to release the block
    //         if (t_block_ >= kTimeBlock_) {
    //             pumping_block_ = false;
    //             was_extending_ = false; // Reset sequence, user must extend again to pump
    //         }
    //     } else {
    //         // Normal flexion behavior (e.g., reaching back slowly)
    //         // We just let the negative velocity pass through.
    //         was_extending_ = false; 
    //     }
    // }
}

void LawCEAC::ComputeAnatomicalRotations()
{
    // 1. Map raw double arrays to Eigen Quaternions
    Eigen::Quaterniond q_hip(q_hip_[0], q_hip_[1], q_hip_[2], q_hip_[3]);
    Eigen::Quaterniond q_trunk(q_torso_[0], q_torso_[1], q_torso_[2], q_torso_[3]);
    Eigen::Quaterniond q_hum(q_humerus_[0], q_humerus_[1], q_humerus_[2], q_humerus_[3]);
    Eigen::Quaterniond q_fa(q_forearm_[0], q_forearm_[1], q_forearm_[2], q_forearm_[3]);

    // SAFEGUARD: Prevent [0,0,0,0] from destroying the math
    if (q_hip.norm() < 0.1)   q_hip   = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    if (q_trunk.norm() < 0.1) q_trunk = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    if (q_hum.norm() < 0.1)   q_hum   = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    if (q_fa.norm() < 0.1)    q_fa    = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);

    // 2. Establish the Relative Kinematic Chain
    Eigen::Quaterniond q_trunk2hip = q_hip.conjugate() * q_trunk;
    Eigen::Quaterniond q_hum2trunk = q_trunk.conjugate() * q_hum;
    Eigen::Quaterniond q_fa2hip  = q_hip.conjugate() * q_fa;

    double q_rel[4];
    double q_abs[4];
    double angles[3];
    double angles_abs[3];

    // ---------------------------------------------------------
    // 3. TRUNK Angles (Relative to Hip)
    // For sequence "xyz": angles = [rotX, rotY, rotZ]
    // ---------------------------------------------------------
    q_abs[0] = q_trunk.w();
    q_abs[1] = q_trunk.x();
    q_abs[2] = q_trunk.y();
    q_abs[3] = q_trunk.z();
    q_rel[0] = q_trunk2hip.w();
    q_rel[1] = q_trunk2hip.x();
    q_rel[2] = q_trunk2hip.y();
    q_rel[3] = q_trunk2hip.z();
    ExtractEulerFromQuat(q_rel, "xyz", angles);
    ExtractEulerFromQuat(q_abs, "xyz", angles_abs); // xyz -> no, zyx -> no, xzy -> no, yxz -> no, yzx -> no, zxy -> no
    pitch_torso_ = angles_abs[0];
    roll_torso_ = angles_abs[1];
    yaw_torso_ = angles[2];
    
    // yaw_torso_ = angles[2];

    // ---------------------------------------------------------
    // 4. HUMERUS Angles (Relative to Trunk)
    // ---------------------------------------------------------
    q_rel[0] = q_hum2trunk.w();
    q_rel[1] = q_hum2trunk.x();
    q_rel[2] = q_hum2trunk.y();
    q_rel[3] = q_hum2trunk.z();
    ExtractEulerFromQuat(q_rel, "xyz", angles);
    yaw_humerus_ = angles[2];
    roll_humerus_ = angles[1];
    pitch_humerus_ = angles[0];

    // ---------------------------------------------------------
    // 5. FOREARM Angles (Relative to Hip)
    // ---------------------------------------------------------
    q_rel[0] = q_fa2hip.w();
    q_rel[1] = q_fa2hip.x();
    q_rel[2] = q_fa2hip.y();
    q_rel[3] = q_fa2hip.z();
    q_abs[0] = q_fa.w();
    q_abs[1] = q_fa.x();
    q_abs[2] = q_fa.y();
    q_abs[3] = q_fa.z();
    ExtractEulerFromQuat(q_rel, "zxy", angles); // xyz -> no, zyx -> no, xzy -> no, yxz -> no, yzx -> no, zxy -> no
    ExtractEulerFromQuat(q_abs, "yzx", angles_abs);
    yaw_forearm_ = angles[0];
    roll_forearm_ = angles[1];
    pitch_forearm_ = angles[2];

    // ---------------------------------------------------------
    // 6. Final Control Variables
    // ---------------------------------------------------------
    shoulder_rot_ = 0*(yaw_humerus_ + shoulder_pos_) * (M_PI / 180.0); 
}

void LawCEAC::printQuaternionsAndAnatomicalAngles()
{
    printf("\033[2J\033[H"); // Clear screen and move cursor to top
    printf("╔═══════════════════════════════════════════════════════════╗\n");
    printf("║          CEAC Control - Anatomical Angles (50Hz)          ║\n");
    printf("╚═══════════════════════════════════════════════════════════╝\n\n");
    
    printf("Torso    │ Yaw: %7.1f° │ Pitch: %7.1f° │ Roll: %7.1f°\n", 
           yaw_torso_, pitch_torso_, roll_torso_);
    printf("Humerus  │ Yaw: %7.1f° │ Pitch: %7.1f° │ Roll: %7.1f°\n", 
           yaw_humerus_, pitch_humerus_, roll_humerus_);
    printf("Forearm  │ Yaw: %7.1f° │ Pitch: %7.1f° │ Roll: %7.1f°\n", 
           yaw_forearm_, pitch_forearm_, roll_forearm_);
    printf("shoulder: %7.1f° │ elbow: %7.1f° │ wrist: %7.1f°\n", 
           shoulder_velocity_, elbowVelocity_, wrist_velocity_);
    printf("Shoulder │ Rotation: %8.4f rad\n\n", shoulder_rot_);

    
    // printf("Hip     │ [%6.3f, %6.3f, %6.3f, %6.3f]\n", 
    //        q_hip_[0], q_hip_[1], q_hip_[2], q_hip_[3]);
    // printf("Torso   │ [%6.3f, %6.3f, %6.3f, %6.3f]\n", 
    //        q_torso_[0], q_torso_[1], q_torso_[2], q_torso_[3]);
    // printf("Humerus │ [%6.3f, %6.3f, %6.3f, %6.3f]\n", 
    //        q_humerus_[0], q_humerus_[1], q_humerus_[2], q_humerus_[3]);
    // printf("Forearm │ [%6.3f, %6.3f, %6.3f, %6.3f]\n", 
    //        q_forearm_[0], q_forearm_[1], q_forearm_[2], q_forearm_[3]);
}

inline double clamp(double v) {
    return (v < -1.0) ? -1.0 : ((v > 1.0) ? 1.0 : v);
}

void ExtractEulerFromQuat(const double q[4], const std::string& sequence, double angles[3]) {
    double w = q[0], x = q[1], y = q[2], z = q[3];

    // 1. Build the 3x3 Rotation Matrix (Direction Cosine Matrix)
    double R[3][3];
    double x2 = x*x, y2 = y*y, z2 = z*z;
    double xy = x*y, xz = x*z, yz = y*z;
    double wx = w*x, wy = w*y, wz = w*z;

    R[0][0] = 1.0 - 2.0*(y2 + z2); R[0][1] = 2.0*(xy - wz);       R[0][2] = 2.0*(xz + wy);
    R[1][0] = 2.0*(xy + wz);       R[1][1] = 1.0 - 2.0*(x2 + z2); R[1][2] = 2.0*(yz - wx);
    R[2][0] = 2.0*(xz - wy);       R[2][1] = 2.0*(yz + wx);       R[2][2] = 1.0 - 2.0*(x2 + y2);

    // 2. Extract angles based on the requested sequence
    // Output array corresponds to the order of the string (e.g., "xyz" -> angles[0]=X, angles[1]=Y, angles[2]=Z)
    
    // ==========================================
    // TAIT-BRYAN SEQUENCES (Distinct Axes)
    // ==========================================
    if (sequence == "xyz") {
        if (std::abs(R[0][2]) < 0.999) {
            angles[0] = std::atan2(-R[1][2], R[2][2]);
            angles[1] = std::asin(clamp(R[0][2]));
            angles[2] = std::atan2(-R[0][1], R[0][0]);
        } else { // Gimbal Lock
            angles[0] = std::atan2(R[2][1], R[1][1]);
            angles[1] = (R[0][2] > 0) ? M_PI/2.0 : -M_PI/2.0;
            angles[2] = 0.0;
        }
    } 
    else if (sequence == "xzy") {
        if (std::abs(R[0][1]) < 0.999) {
            angles[0] = std::atan2(R[2][1], R[1][1]);
            angles[1] = std::asin(clamp(-R[0][1]));
            angles[2] = std::atan2(R[0][2], R[0][0]);
        } else {
            angles[0] = std::atan2(-R[1][2], R[2][2]);
            angles[1] = (R[0][1] < 0) ? M_PI/2.0 : -M_PI/2.0;
            angles[2] = 0.0;
        }
    }
    else if (sequence == "yxz") {
        if (std::abs(R[1][2]) < 0.999) {
            angles[0] = std::asin(clamp(-R[1][2]));
            angles[1] = std::atan2(R[0][2], R[2][2]);
            angles[2] = std::atan2(R[1][0], R[1][1]);
        } else {
            angles[0] = (R[1][2] < 0) ? M_PI/2.0 : -M_PI/2.0;
            angles[1] = std::atan2(-R[2][0], R[0][0]);
            angles[2] = 0.0;
        }
    }
    else if (sequence == "yzx") {
        if (std::abs(R[1][0]) < 0.999) {
            angles[0] = std::atan2(-R[1][2], R[1][1]);
            angles[1] = std::atan2(-R[2][0], R[0][0]);
            angles[2] = std::asin(clamp(R[1][0]));
        } else {
            angles[0] = 0.0;
            angles[1] = std::atan2(R[0][2], R[2][2]);
            angles[2] = (R[1][0] > 0) ? M_PI/2.0 : -M_PI/2.0;
        }
    }
    else if (sequence == "zxy") {
        if (std::abs(R[2][1]) < 0.999) {
            angles[0] = std::asin(clamp(R[2][1]));
            angles[1] = std::atan2(-R[2][0], R[2][2]);
            angles[2] = std::atan2(-R[0][1], R[1][1]);
        } else {
            angles[0] = (R[2][1] > 0) ? M_PI/2.0 : -M_PI/2.0;
            angles[1] = 0.0;
            angles[2] = std::atan2(R[1][0], R[0][0]);
        }
    }
    else if (sequence == "zyx") {
        if (std::abs(R[2][0]) < 0.999) {
            angles[0] = std::atan2(R[2][1], R[2][2]);
            angles[1] = std::asin(clamp(-R[2][0]));
            angles[2] = std::atan2(R[1][0], R[0][0]);
        } else {
            angles[0] = 0.0;
            angles[1] = (R[2][0] < 0) ? M_PI/2.0 : -M_PI/2.0;
            angles[2] = std::atan2(-R[0][1], R[0][2]);
        }
    }

    // ==========================================
    // PROPER EULER SEQUENCES (Repeating Axes)
    // ==========================================
    else if (sequence == "xyx") {
        if (std::abs(R[0][0]) < 0.999) {
            angles[0] = std::atan2(R[1][0], -R[2][0]);
            angles[1] = std::acos(clamp(R[0][0]));
            angles[2] = std::atan2(R[0][1], R[0][2]);
        } else {
            angles[0] = std::atan2(R[2][1], R[1][1]);
            angles[1] = (R[0][0] > 0) ? 0.0 : M_PI;
            angles[2] = 0.0;
        }
    }
    else if (sequence == "xzx") {
        if (std::abs(R[0][0]) < 0.999) {
            angles[0] = std::atan2(R[2][0], R[1][0]);
            angles[1] = std::acos(clamp(R[0][0]));
            angles[2] = std::atan2(R[0][2], -R[0][1]);
        } else {
            angles[0] = std::atan2(-R[1][2], R[2][2]);
            angles[1] = (R[0][0] > 0) ? 0.0 : M_PI;
            angles[2] = 0.0;
        }
    }
    else if (sequence == "yxy") {
        if (std::abs(R[1][1]) < 0.999) {
            angles[0] = std::atan2(R[0][1], R[2][1]);
            angles[1] = std::acos(clamp(R[1][1]));
            angles[2] = std::atan2(R[1][0], -R[1][2]);
        } else {
            angles[0] = std::atan2(-R[2][0], R[0][0]);
            angles[1] = (R[1][1] > 0) ? 0.0 : M_PI;
            angles[2] = 0.0;
        }
    }
    else if (sequence == "yzy") {
        if (std::abs(R[1][1]) < 0.999) {
            angles[0] = std::atan2(R[2][1], -R[0][1]);
            angles[1] = std::acos(clamp(R[1][1]));
            angles[2] = std::atan2(R[1][2], R[1][0]);
        } else {
            angles[0] = std::atan2(R[0][2], R[2][2]);
            angles[1] = (R[1][1] > 0) ? 0.0 : M_PI;
            angles[2] = 0.0;
        }
    }
    else if (sequence == "zxz") {
        if (std::abs(R[2][2]) < 0.999) {
            angles[0] = std::atan2(R[0][2], -R[1][2]);
            angles[1] = std::acos(clamp(R[2][2]));
            angles[2] = std::atan2(R[2][0], R[2][1]);
        } else {
            angles[0] = std::atan2(-R[1][0], R[0][0]);
            angles[1] = (R[2][2] > 0) ? 0.0 : M_PI;
            angles[2] = 0.0;
        }
    }
    else if (sequence == "zyz") {
        if (std::abs(R[2][2]) < 0.999) {
            angles[0] = std::atan2(R[1][2], R[0][2]);
            angles[1] = std::acos(clamp(R[2][2]));
            angles[2] = std::atan2(R[2][1], -R[2][0]);
        } else {
            angles[0] = std::atan2(R[0][1], R[1][1]);
            angles[1] = (R[2][2] > 0) ? 0.0 : M_PI;
            angles[2] = 0.0;
        }
    } else {
        std::cerr << "Invalid Euler Sequence!" << std::endl;
    }

    // Convert radians to degrees
    angles[0] *= (180.0 / M_PI);
    angles[1] *= (180.0 / M_PI);
    angles[2] *= (180.0 / M_PI);
}