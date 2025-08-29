#include "lawvive.h"
#include "utils/log/log.h"
#include <eigen3/Eigen/Geometry>
#include <math.h>

LawVive::LawVive()
{
}

LawVive::~LawVive()
{
}
/// @brief getVIVEData gets the VIVE data from the VIVE tracker
/// @details This function gets the VIVE data from the VIVE tracker and stores the data in the variables q_control, t_control, q_ref, t_ref
void LawVive::getVIVEData()
{
    // Store last valid data as static to persist between calls
    static Eigen::Quaterniond last_q_control;
    static Eigen::Vector3d last_t_control;
    static Eigen::Quaterniond last_q_ref;
    static Eigen::Vector3d last_t_ref;

    if (data_.rigidBodies.size() >= 1) {
        //// control tracker  
        // Process primary tracker (index 0)
        Eigen::Quaterniond new_q_control(
            data_.rigidBodies[0].qw,
            data_.rigidBodies[0].qx,
            data_.rigidBodies[0].qy,
            data_.rigidBodies[0].qz
        );
        
        Eigen::Vector3d new_t_control(
            data_.rigidBodies[0].x,
            data_.rigidBodies[0].y,
            data_.rigidBodies[0].z
        );

        // Update primary tracker data
        q_control = new_q_control.normalized();
        t_control = new_t_control;
        last_q_control = q_control;
        last_t_control = t_control;
    }
        
    //// reference tracker
    // Process secondary tracker if available (index 1)
    if (data_.rigidBodies.size() > 1) {
        Eigen::Quaterniond new_q_ref(
            data_.rigidBodies[1].qw,
            data_.rigidBodies[1].qx,
            data_.rigidBodies[1].qy,
            data_.rigidBodies[1].qz
        );
        
        Eigen::Vector3d new_t_ref(
            data_.rigidBodies[1].x,
            data_.rigidBodies[1].y,
            data_.rigidBodies[1].z
        );

        q_ref = new_q_ref.normalized();
        t_ref = new_t_ref;
        last_q_ref = q_ref;
        last_t_ref = t_ref;
    }
}

bool LawVive::InitReferencePositions(int vive)
{
    if (vive == 1) {
        // Determine required number of trackers
        unsigned int requiredTrackers = 0;
        if (controlMode_ == 3)
            requiredTrackers = 2;
        else if (controlMode_ == 1 ||controlMode_ == 2)
            requiredTrackers = 1;
        else
            requiredTrackers = 0; // Mode 4

        VIVE_data_t data;


        if (data_.rigidBodies.size() >= requiredTrackers) {
            std::cout << "Number of detected trackers: " << data_.rigidBodies.size() << std::endl;
            // Proceed with initialization
        } else {
            std::cerr << "Not enough trackers detected, retrying..." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            return false;
        }

        // Initialize reference positions based on control mode
        if (controlMode_ == 3) {
            // Initialize reference positions using the first two trackers
            ComputeRelativeTransformation(x_ref_, y_ref_, z_ref_);  
            initial_y_reference_=y_ref_;
            std::cout << "Initial y_ref reference: " << initial_y_reference_ <<". (initial y-Distance between tracker 1 and 2)"<< std::endl;
        } else if (controlMode_ == 2) {
            // Initialize reference orientation using the first tracker
            computeRollPitchYaw(0, pitch_reference_, roll_reference_, yaw_reference_);
            initial_roll_reference_ = roll_reference_;
            std::cout << "Initial roll reference: " << roll_reference_ << std::endl;
        } else if (controlMode_ == 1)
        {
            // Get VIVE data using existing method
            getVIVEData();
            // Store initial transformation
            T_initial_ = Eigen::Isometry3d::Identity();
            T_initial_.linear() = q_control.normalized().toRotationMatrix();
            T_initial_.translation() = t_control;
            initial_y_reference_=y_ref_;
            std::cout << "Reference Frame set! Dont move your feet now!"<< std::endl;
        }
    }
    else roll_reference_ = roll_; // if Ng IMU is used
    // Initialize the initial roll reference
    initial_roll_reference_ = roll_reference_;
    return true;
}

void LawVive::ComputeRelativeTransformation(double &x, double &y, double &z)    
{
    getVIVEData();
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

void LawVive::get_tracker_pos(int trackerIndex, double(&pos)[3])
{
    if (trackerIndex < 0 || trackerIndex >= data_.rigidBodies.size()) {
        std::cerr << "Invalid tracker index" << std::endl;
        return;
    }
    pos[0] = data_.rigidBodies[trackerIndex].x;
    pos[1] = data_.rigidBodies[trackerIndex].y;
    pos[2] = data_.rigidBodies[trackerIndex].z;
    // printf("Tracker %d position: (%.2f, %.2f, %.2f)\n", trackerIndex, pos[0], pos[1], pos[2]);
}

void LawVive::computeRollPitchYaw(int trackerIndex, double &pitch_output, double &roll_output, double &yaw_output)
{
    /**
     * @brief Computes roll, pitch, and yaw angles from VIVE tracker quaternion data
     * 
     * This function extracts orientation data from VIVE trackers and converts quaternion
     * representation to Euler angles (roll, pitch, yaw) in degrees using XYZ rotation sequence.
     * 
     * @param VIVE Flag indicating data source (1 = VIVE data, 0 = IMU data)
     * @param trackerIndex Index of the tracker to use (0 = control tracker, other = reference tracker)
     * @param pitch_output Reference to store computed pitch angle in degrees (Y-axis rotation)
     * @param roll_output Reference to store computed roll angle in degrees (X-axis rotation, negated)
     * @param yaw_output Reference to store computed yaw angle in degrees (Z-axis rotation)
     * 
     * @note The function calls getVIVEData() internally to refresh tracker data
     * @note Roll output is negated for coordinate system alignment
     * @note Pitch calculation includes clamping to prevent numerical issues with asin
     */
    // int vive = 1 then vive data is used, otherwise the IMU data is used
    // Get VIVE data using existing method

    // Use q_control directly (already normalized in getVIVEData)
    Eigen::Quaterniond q = (trackerIndex == 0) ? q_control : q_ref;

    // Compute Euler angles in XYZ sequence (roll, pitch, yaw)
    double t0 = 2.0 * (q.w() * q.x() + q.y() * q.z());
    double t1 = 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y());
    double roll = std::atan2(t0, t1);

    double t2 = 2.0 * (q.w() * q.y() - q.z() * q.x());
    t2 = std::clamp(t2, -1.0, 1.0);
    double pitch = std::asin(t2);

    double t3 = 2.0 * (q.w() * q.z() + q.x() * q.y());
    double t4 = 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
    double yaw = std::atan2(t3, t4);

    // Convert radians to degrees
    roll_output = -roll * (180.0 / M_PI);   // Roll (X-axis rotation)
    pitch_output = pitch * (180.0 / M_PI);   // Pitch (Y-axis rotation)
    yaw_output = yaw * (180.0 / M_PI);      // Yaw (Z-axis rotation)
}


////////////////////////////////////////////////////////////////////////////////
////////////////////////////// Control Modes ///////////////////////////////////
///////////////////////////////////////////////////////////////////////////////


////////////////////////////////////// Control Mode 1 /////////////////////////////////////////////////
/// @brief CCC control mode 1: Elbow control based on y-coordinate with a single tracker
/// @details This mode controls the elbow based on the y-coordinate of the tracker in the initial frame.
/// @note This control mode only works with a stationary subject (no walking).
/// @param y_t y-coordinate of the tracker in the initial frame
/// @param y_ref reference y-coordinate in the initial frame
/// @param cutoffFrequencyElbow cutoff frequency for the low-pass filter
/// @param deadzoneElbow deadzone for the elbow control
/// @param controlGain control gain for the elbow
void LawVive::CEAC_control_Mode1(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_)
{
    computeRollPitchYaw(0, pitch_, roll_, yaw_);    

    Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();
    T_current.linear() = q_control.normalized().toRotationMatrix();
    T_current.translation() = t_control;

    // Transform current position to initial coordinate system
    Eigen::Isometry3d T_relative = T_initial_.inverse() * T_current;
    
    // Extract z-coordinate in initial local frame
    x_t_= T_relative.translation().x();
    y_t_ = T_relative.translation().y();
    z_t_ = T_relative.translation().z();
    
    // Only update reference if z is positive
    if (y_ref_ <= 0)
    {
        LowPassFilter(cutoffFrequencyElbow_, y_t_, y_ref_);
    }
    else
    {
        y_ref_ = 0;
    }
    // std::cout << "x_t:" << x_t_ << "y_t:" << y_t_ <<"z_t: " << z_t_ << std::endl;
    // Calculate and set elbow speed
    double epsilonElbow = y_t_ - y_ref_;

    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        if(flex_limit_ || ext_limit_)
        {
            Led_color_ = LedStrip::purple;
        }
        else
        {
            Led_color_= LedStrip::green;
        }
    }
    else
    {
        elbowVelocity_ = 0;
        Led_color_ = LedStrip::red;
    }
    elbow_vel_=elbowVelocity_;
    wrist_vel_=0;
}
////////////////////////////////////// Control Mode 2 /////////////////////////////////////////////////
/// @brief CCC control mode 2: Elbow control based on roll angle with a single tracker
/// @details This mode controls the elbow based on the roll angle of the tracker in the initial frame.
/// @note This control mode works also with a walking subject).
/// @param roll roll angle of the tracker in the initial frame
/// @param roll_reference reference roll angle in the initial frame
/// @param cutoffFrequencyElbow cutoff frequency for the low-pass filter
/// @param deadzoneElbow deadzone for the elbow control
/// @param controlGain control gain for the elbow

void LawVive::CEAC_control_Mode2(int vive, double &elbow_vel_,LedStrip::color &Led_color_)
{   
    /// @param vive flag (0 = IMU, 1 = vive)

    // Use the first tracker (index 0)
    if(vive==1) computeRollPitchYaw(0, pitch_, roll_, yaw_);   
    LowPassFilter(cutoffFrequencyElbow_, roll_, roll_reference_);
    // Ensure the reference posture does not go beyond the initial posture
    // CCC when negative angle //if (roll_reference_ <= initial_roll_reference_) roll_reference_ = initial_roll_reference_; // weird when state switch is used.
    // std::cout << "Roll: " << roll_ << "Roll reference: " << roll_reference_ << "Initial roll reference: " << initial_roll_reference_ << std::endl;
    //LowPassFilter(cutoffFrequencyWrist_, yaw_, yaw_reference_);
    // Calculate and set elbow speed
    double epsilonElbow = roll_ - roll_reference_;

    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        if(flex_limit_||ext_limit_)
        {
            Led_color_ = LedStrip::purple;
        }
        else
        {
            Led_color_ = LedStrip::green;
        }
    }
    else
    {
        elbowVelocity_ = 0;
        Led_color_ = LedStrip::red;
    }
    if (abs(elbowVelocity_)>max_elbow_vel_)
    {
        elbowVelocity_=copysign(max_elbow_vel_,elbowVelocity_);
    }
    elbow_vel_=elbowVelocity_;

    // Calculate and set wrist speed
    // double epsilonWrist = yaw_ - yaw_reference_;
    // if (std::abs(epsilonWrist) > deadzoneWrist_)
    // {
    //     wristVelocity_ = controlGainWrist_ * (epsilonWrist - copysign(deadzoneWrist_, epsilonWrist));
    //     //uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., std::abs(wristVelocity_) * 1.27));
    //     wrist_vel_=wristVelocity_;
    // }
    // else
    // {
    //     wrist_vel_=0;
    // }
}
////////////////////////////////////// Control Mode 3 /////////////////////////////////////////////////
/// @brief CCC control mode 3: Control of elbow on distance betweenn hip and trunk trackers
/// @details This mode controls the elbow based on the distance between the hip and trunk trackers.
/// @note This control mode works also with a walking subject).
/// @param x_t x-coordinate of the trunk tracker in the hip tracker's frame
/// @param x_ref reference x-coordinate in the hip tracker's frame
/// @param y_t y-coordinate of the trunk tracker in the hip tracker's frame
/// @param y_ref reference y-coordinate in the hip tracker's frame
/// @param z_t z-coordinate of the trunk tracker in the hip tracker's frame
/// @param z_ref reference z-coordinate in the hip tracker's frame
/// @param cutoffFrequencyElbow cutoff frequency for the low-pass filter
/// @param cutoffFrequencyWrist cutoff frequency for the low-pass filter
/// @param deadzoneElbow deadzone for the elbow control
/// @param deadzoneWrist deadzone for the wrist control
/// @param controlGain control gain for the elbow
/// @param controlGainWrist control gain for the wrist

void LawVive::CEAC_control_Mode3(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_)
{
    ComputeRelativeTransformation(x_t_,y_t_,z_t_);  
    // computeRollPitchYaw(0, pitch_, roll_, yaw_);   
    // problem: getViveData will be here used twice... 

    // Update references with low-pass filter
    LowPassFilter(cutoffFrequencyElbow_, y_t_, y_ref_);
    LowPassFilter(cutoffFrequencyWrist_, x_t_, x_ref_);
    if (y_ref_ >= initial_y_reference_) y_ref_ = initial_y_reference_;

    //std::cout << "x: " << x_t_ << ", y: " << y_t_ << ", z: " << z_t_ << std::endl;
    // Control elbow based on y-coordinate
    double epsilonElbow = y_t_ - y_ref_;
    //std::cout << "y: " << y_t_ << ", y_ref: " << y_ref_ << ", error: " << epsilonElbow << std::endl;

    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        if(flex_limit_ || ext_limit_)
        {
            Led_color_ = LedStrip::purple;
        }
        else
        {
            Led_color_ = LedStrip::green;
        }
    }
    else
    {
        elbowVelocity_ = 0;
        Led_color_ = LedStrip::red;
    }
    elbow_vel_ = elbowVelocity_;
    // Control wrist based on x-coordinate
    double epsilonWrist = x_t_ - x_ref_;
    if (std::abs(epsilonWrist) > deadzoneWrist_)
    {
        wristVelocity_ = controlGainWrist_ * (epsilonWrist - copysign(deadzoneWrist_, epsilonWrist));
        //uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., std::abs(wristVelocity_) * 1.27));
        wrist_vel_=wristVelocity_;
    }
    else
    {
        wrist_vel_=0;
    }
}

void LawVive::CEAC_control_Mode4(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_)
{
    std::cout << "Control mode: " << controlMode_ << ". Not yet coded..." <<std::endl;
}
void LawVive::CEAC_control_Mode5(double &elbow_vel_,double &wrist_vel_,LedStrip::color &Led_color_)
{
    std::cout << "Control mode: " << controlMode_ << ". Not yet coded..." <<std::endl;
}

void LawVive::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // double dt = exec_time_ * 1e-6;  // Convert microseconds to seconds if necessary
    double dt = 0.04;
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = dt / (tau + dt);
    output = alpha * input + (1.0 - alpha) * output;
}

void LawVive::setElbowControlGain(double gain)
{
    controlGain_ = gain;
}
void LawVive::setWristControlGain(double gain)
{
    controlGainWrist_ = gain;
}
void LawVive::setElbowDeadzone(double deadzone)
{
    deadzoneElbow_ = deadzone;
}
void LawVive::setWristDeadzone(double deadzone)
{
    deadzoneWrist_ = deadzone;
}
void LawVive::setElbowCutoffFrequency(double frequency)
{
    cutoffFrequencyElbow_ = frequency;
}
void LawVive::setWristCutoffFrequency(double frequency)
{
    cutoffFrequencyWrist_ = frequency;
}
void LawVive::setControlMode(int mode)
{
    controlMode_ = mode;
}