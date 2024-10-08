#include "ElbowLpCCCVIVE.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>
#include <ctime>
#include <random>
#define samplingPeriod 0.05

ElbowLpCCCVIVE::ElbowLpCCCVIVE(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("ElbowLpCCCVIVE.cpp", samplingPeriod)
    , robot_(robot)
{
    // Initialize VIVE listener
    checkVIVE = check_ptr(robot_->sensors.vive);
    if(!checkVIVE) throw std::runtime_error("VIVE Listener not working!");
    if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl)) || robot_->joints.elbow_flexion->address() == 0x83) 
    {
        throw std::runtime_error("ElbowLpCCCVIVE is missing components");
    }

    _menu->set_code("ElCCC");
    _menu->set_description("ElbowLpCCCVIVE control mode");
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.empty()) arg = "1"; handSpeed_ = std::stoi(arg); });
    _menu->add_item("g", "Set gain CCC ELBOW", [this](std::string arg){double temp = std::stod(arg); controlGain_ = temp;});
    _menu->add_item("gw", "Set gain CCC WRIST", [this](std::string arg){double temp = std::stod(arg); controlGainWrist_ = temp;});
    _menu->add_item("d", "Set deadzone CCC ELBOW", [this](std::string arg){double temp = std::stod(arg); deadzoneElbow_ = temp;});
    _menu->add_item("dw", "Set deadzone CCC WRIST", [this](std::string arg){double temp = std::stod(arg); deadzoneWrist_ = temp;});
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) {
        try {
            double temp = std::stod(arg);
            if (temp >= minCutoffFreq && temp <= maxCutoffFreq) {
                cutoffFrequencyElbow_ = temp;
                std::cout << "Setting cutoffFrequencyElbow_ to " << cutoffFrequencyElbow_ << " Hz" << std::endl;
            } else {
                std::cout << "Invalid input. Frequency must be between " << minCutoffFreq << " Hz and " << maxCutoffFreq << " Hz." << std::endl;
            }
        } catch (const std::exception& e) {
            std::cout << "Invalid input. Please enter a valid number." << std::endl;
        }
    });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) {
        try {
            double temp = std::stod(arg);
            if (temp >= minCutoffFreq && temp <= maxCutoffFreq) {
                cutoffFrequencyWrist_ = temp;
                std::cout << "Setting cutoffFrequencyWirst_ to " << cutoffFrequencyWrist_ << " Hz" << std::endl;
            } else {
                std::cout << "Invalid input. Frequency must be between " << minCutoffFreq << " Hz and " << maxCutoffFreq << " Hz." << std::endl;
            }
        } catch (const std::exception& e) {
            std::cout << "Invalid input. Please enter a valid number." << std::endl;
        }
    });
    _menu->add_item("mode", "Set control mode (1: translation, 2: orientation, 3: combined)", [this](std::string arg) { 
        controlMode_ = std::stoi(arg); 
        std::cout << "controlMode set to " << controlMode_ << std::endl;
    });


    // Initialize actions for wrist and hand
    wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(40); },  // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->forward(40); },   // Turn left (pronation)
                      [this]() { robot_->joints.wrist_pronation->forward(0); } };  // Stop
    handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop

    actionsArray_ = { wristActions_, handActions_ };
}

ElbowLpCCCVIVE::~ElbowLpCCCVIVE()
{
    stop_and_join();
}

bool ElbowLpCCCVIVE::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();
    //robot_->joints.elbow_flexion->move_to(90, 30, true);
    robot_->sensors.vive->begin(5005); 

    std::cout << "Setup and calibration done" << std::endl;
    InitReferencePositions();
    std::cout << "Reference positions initialized" << std::endl;
    startTime_ = clock::now();
    exec_time = 0.05 * 0.000001;
    return true;
}

void ElbowLpCCCVIVE::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
    _output_file.close();
}

void ElbowLpCCCVIVE::loop(double dt, clock::time_point time)
{
    handleButtons();
    switch (controlMode_)
    {
        case 1:
            CCC_control_Mode1();
            break;
        case 2:
            CCC_control_Mode2();
            break;
        case 3:
            CCC_control_Mode3();
            break;
        default:
            CCC_control_Mode1();
            break;
    }
    exec_time = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();
    SendDataMqtt();
    startTime_ = clock::now();
}

void ElbowLpCCCVIVE::InitReferencePositions()
{
    // Get initial positions from VIVE trackers
    int attempts = 0;
    VIVE_data_t data;
    while (attempts < 100) {
        robot_->sensors.vive->update();
        data = robot_->sensors.vive->get_last_data();
        if (data.rigidBodies.size() >= 2) {
            std::cout << "Number of detected trackers: " << data.rigidBodies.size() << std::endl;
            // Proceed with initialization
            break;
        } else {
            std::cerr << "Not enough trackers detected, retrying..." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            attempts++;
        }
    }
    if (attempts == 100) {
        throw std::runtime_error("Not enough rigid bodies detected from VIVE data");
    }


    // Compute the relative transformation
    Eigen::Vector3d vector_12;
    ComputeRelativeTransformation(data, vector_12);

    // Set reference positions in cm
    x_ref_ = vector_12.x() * 100.0;
    y_ref_ = vector_12.y() * 100.0;  // Initialize y_ref_ with the initial y displacement
    forwardBend_ref2_ = atan2(y_ref_,z_dist_trackers_); // angle will be lowpassed
    z_dist_trackers_ = abs(data.rigidBodies[0].y-data.rigidBodies[1].y) * 100.0;
    // Initialize reference orientation
    Eigen::Quaterniond q2(
        data.rigidBodies[1].qw,
        data.rigidBodies[1].qx,
        data.rigidBodies[1].qy,
        data.rigidBodies[1].qz
    );
    orientation_ref_ = q2.normalized();
}

void ElbowLpCCCVIVE::CCC_control_Mode1()
{
    // Update VIVE data
    robot_->sensors.vive->update();
    VIVE_data_t data = robot_->sensors.vive->get_last_data();

    if (data.rigidBodies.size() < 2)
    {
        std::cerr << "Not enough trackers detected from VIVE data" << std::endl;
        return;
    }

    // Compute the relative transformation
    Eigen::Vector3d vector_12;
    ComputeRelativeTransformation(data, vector_12);

    // Calculate forward bend angle
    y_t_ = vector_12.y() * 100.0; 
    LowPassFilter(cutoffFrequencyElbow_,y_t_, y_ref_);
    forwardBend_ = atan2(y_t_,z_dist_trackers_);
    forwardBend_ref_ = atan2(y_ref_,z_dist_trackers_); // distance is lowpassed
    LowPassFilter(cutoffFrequencyElbow_, forwardBend_,forwardBend_ref2_); // angle is lowpassed    

    // Calculate and set elbow speed
    double epsilonElbow = y_t_ - y_ref_;
    //double epsilonElbow = forwardBend_ - forwardBend_ref2_;
    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        robot_->user_feedback.leds->set(LedStrip::green, 11);
    }
    else
    {
        elbowVelocity_ = 0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;
    
    // Calculate sideways bend angle
    x_t_ = vector_12.x() * 100.0;
    LowPassFilter(cutoffFrequencyWrist_,x_t_, x_ref_);
    sidewaysBend_ = atan2(x_t_,z_dist_trackers_);
    sidewaysBend_ref_ = atan2(x_ref_,z_dist_trackers_); // distance is lowpassed
    LowPassFilter(cutoffFrequencyElbow_, sidewaysBend_,sidewaysBend_ref2_); // angle is lowpassed    

    // Calculate and set wrist speed
    double epsilonWrist = x_t_ - x_ref_;
    //double epislonWrist = sidewaysBend_-sidewaysBend_ref2_;
    if (std::abs(epsilonWrist) > deadzoneWrist_)
    {
        wristVelocity_ = controlGainWrist_ * (epsilonWrist - copysign(deadzoneWrist_, epsilonWrist));
        uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., std::abs(wristVelocity_) * 1.27));
        if (wristVelocity_ > 0)
            robot_->joints.wrist_pronation->forward(absVelWrist);
        else
            robot_->joints.wrist_pronation->backward(absVelWrist);
    }
    else
    {
        robot_->joints.wrist_pronation->forward(0);
    }
}

void ElbowLpCCCVIVE::CCC_control_Mode2()
{
    // Update VIVE data
    robot_->sensors.vive->update();
    VIVE_data_t data = robot_->sensors.vive->get_last_data();

    if (data.rigidBodies.size() < 2)
    {
        std::cerr << "Not enough trackers detected from VIVE data" << std::endl;
        return;
    }

    // Get current orientation of the second tracker
    Eigen::Quaterniond q2(
        data.rigidBodies[1].qw,
        data.rigidBodies[1].qx,
        data.rigidBodies[1].qy,
        data.rigidBodies[1].qz
    );
    q2.normalize();
    orientation_current_ = q2;

    // Compute relative rotation between current orientation and reference orientation
    Eigen::Quaterniond delta_q = orientation_ref_.inverse() * q2;

    // Extract Euler angles (roll, pitch, yaw)
    Eigen::Vector3d euler_angles = delta_q.toRotationMatrix().eulerAngles(0, 1, 2);

    roll_ = euler_angles[0];  // Rotation around X-axis (elbow control)
    pitch_ = euler_angles[1]; // Rotation around Y-axis (wrist control)

    // Low-pass filter the rotations
    LowPassFilter(cutoffFrequencyElbow_, roll_, roll_filtered_);
    LowPassFilter(cutoffFrequencyWrist_, pitch_, pitch_filtered_);

    // Calculate and set elbow speed
    double epsilonElbow = roll_-roll_filtered_;
    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        robot_->user_feedback.leds->set(LedStrip::green, 11);
    }
    else
    {
        elbowVelocity_ = 0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;

    // Calculate and set wrist speed
    double epsilonWrist = pitch_-pitch_filtered_;
    if (std::abs(epsilonWrist) > deadzoneWrist_)
    {
        wristVelocity_ = controlGainWrist_ * (epsilonWrist - copysign(deadzoneWrist_, epsilonWrist));
        uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., std::abs(wristVelocity_) * 1.27));
        if (wristVelocity_ > 0)
            robot_->joints.wrist_pronation->forward(absVelWrist);
        else
            robot_->joints.wrist_pronation->backward(absVelWrist);
    }
    else
    {
        robot_->joints.wrist_pronation->forward(0);
    }
}

void ElbowLpCCCVIVE::CCC_control_Mode3()
{
    // Update VIVE data
    robot_->sensors.vive->update();
    VIVE_data_t data = robot_->sensors.vive->get_last_data();

    if (data.rigidBodies.size() < 2)
    {
        std::cerr << "Not enough trackers detected from VIVE data" << std::endl;
        return;
    }

    // Translations
    Eigen::Vector3d vector_12;
    ComputeRelativeTransformation(data, vector_12);
    y_t_ = vector_12.y() * 100.0;
    x_t_ = vector_12.x() * 100.0;

    // Calculate forward bend angle (through translations)
    y_t_ = vector_12.y() * 100.0; 
    LowPassFilter(cutoffFrequencyElbow_,y_t_, y_ref_);
    forwardBend_ = atan2(y_t_,z_dist_trackers_);
    forwardBend_ref_ = atan2(y_ref_,z_dist_trackers_); // distance is lowpassed
    LowPassFilter(cutoffFrequencyElbow_, forwardBend_,forwardBend_ref2_); // angle is lowpassed    

    // Calculate sideways bend angle (through translations)
    x_t_ = vector_12.x() * 100.0;
    LowPassFilter(cutoffFrequencyWrist_,x_t_, x_ref_);
    sidewaysBend_ = atan2(x_t_,z_dist_trackers_);
    sidewaysBend_ref_ = atan2(x_ref_,z_dist_trackers_); // distance is lowpassed
    LowPassFilter(cutoffFrequencyElbow_, sidewaysBend_,sidewaysBend_ref2_); // angle is lowpassed 

    // Compute translation-calculated angle errors
    double epsilonElbow_translation = forwardBend_ - forwardBend_ref2_;
    double epsilonWrist_translation = sidewaysBend_ - sidewaysBend_ref2_;

    // Orientations
    Eigen::Quaterniond q2(
        data.rigidBodies[1].qw,
        data.rigidBodies[1].qx,
        data.rigidBodies[1].qy,
        data.rigidBodies[1].qz
    );
    q2.normalize();
    orientation_current_ = q2;

    // Compute relative rotation between current orientation and reference orientation
    Eigen::Quaterniond delta_q = orientation_ref_.inverse() * q2;

    // Extract Euler angles
    Eigen::Vector3d euler_angles = delta_q.toRotationMatrix().eulerAngles(0, 1, 2);

    roll_ = euler_angles[0];  // Rotation around X-axis
    pitch_ = euler_angles[1]; // Rotation around Y-axis

    // Low-pass filter rotations
    LowPassFilter(cutoffFrequencyElbow_, roll_, roll_filtered_);
    LowPassFilter(cutoffFrequencyWrist_, pitch_, pitch_filtered_);

    // Compute orientation errors
    double epsilonElbow_orientation = roll_-roll_filtered_;
    double epsilonWrist_orientation = pitch_-pitch_filtered_;

    // Combine errors
    double epsilonElbow = 0.5*epsilonElbow_translation + 0.5*epsilonElbow_orientation;
    double epsilonWrist = 0.5*epsilonWrist_translation + 0.5*epsilonWrist_orientation;

    // Calculate and set elbow speed
    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        robot_->user_feedback.leds->set(LedStrip::green, 11);
    }
    else
    {
        elbowVelocity_ = 0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;

    // Calculate and set wrist speed
    if (std::abs(epsilonWrist) > deadzoneWrist_)
    {
        wristVelocity_ = controlGainWrist_ * (epsilonWrist - copysign(deadzoneWrist_, epsilonWrist));
        uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., std::abs(wristVelocity_) * 1.27));
        if (wristVelocity_ > 0)
            robot_->joints.wrist_pronation->forward(absVelWrist);
        else
            robot_->joints.wrist_pronation->backward(absVelWrist);
    }
    else
    {
        robot_->joints.wrist_pronation->forward(0);
    }
}


void ElbowLpCCCVIVE::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Ensure exec_time is in seconds
    double dt = exec_time * 1e-6;  // Convert microseconds to seconds if necessary
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = dt / (tau + dt);
    output = alpha * input + (1.0 - alpha) * output;
}
void ElbowLpCCCVIVE::handleButtons()
{
    // Read the button values
    int btn1Value = robot_->btn1;
    int btn2Value = robot_->btn2;
    int btn3Value = robot_->btn3;

    // Handle button 1 and 2 for hand open/close
    // Short-term memory for buttons 1 and 2
    static int prevBtn1Value = 1, prevBtn2Value = 1;  // HIGH when not pressed

    // Detect falling edges (button press)
    bool btn1Pressed = (btn1Value == 0 && prevBtn1Value == 1);
    bool btn2Pressed = (btn2Value == 0 && prevBtn2Value == 1);
    // Detect rising edges (button release)
    bool btnReleased = (btn1Value == 1 && btn2Value == 1 && (prevBtn1Value == 0 || prevBtn2Value == 0));

    if(btn1Pressed) {
        handActions_[0](); // Open hand
        std::cout << "Button 1 pressed: Open hand" << std::endl;
    } else if (btn2Pressed) {
        handActions_[1](); // Close hand
        std::cout << "Button 2 pressed: Close hand" << std::endl;
    } else if (btnReleased) {
        handActions_[2](); // Stop hand
        std::cout << "Buttons released: Stop hand" << std::endl;
    }

    // Update previous button states
    prevBtn1Value = btn1Value;
    prevBtn2Value = btn2Value;

    // Handle button 3 to reset reference positions
    static int prevBtn3Value = 1; // HIGH when not pressed
    bool btn3Pressed = (btn3Value == 0 && prevBtn3Value == 1);

    if(btn3Pressed) {
        // Reset reference positions
        x_ref_ = x_t_;
        y_ref_ = y_t_;
        orientation_ref_ = orientation_current_; // Reset orientation reference
        std::cout << "Button 3 pressed: Reset reference positions and orientations" << std::endl;
    }
    prevBtn3Value = btn3Value;
}

void ElbowLpCCCVIVE::ComputeRelativeTransformation(const VIVE_data_t& data, Eigen::Vector3d& vector_12)
{
    // Extract quaternions and positions for both trackers
    Eigen::Quaterniond q1(
        data.rigidBodies[0].qw,
        data.rigidBodies[0].qx,
        data.rigidBodies[0].qy,
        data.rigidBodies[0].qz
    );
    Eigen::Vector3d t1(
        data.rigidBodies[0].x,
        data.rigidBodies[0].y,
        data.rigidBodies[0].z
    );

    Eigen::Quaterniond q2(
        data.rigidBodies[1].qw,
        data.rigidBodies[1].qx,
        data.rigidBodies[1].qy,
        data.rigidBodies[1].qz
    );
    Eigen::Vector3d t2(
        data.rigidBodies[1].x,
        data.rigidBodies[1].y,
        data.rigidBodies[1].z
    );

    // Construct transformation matrices
    Eigen::Isometry3d T_global_1 = Eigen::Isometry3d::Identity();
    T_global_1.linear() = q1.normalized().toRotationMatrix();
    T_global_1.translation() = t1;

    Eigen::Isometry3d T_global_2 = Eigen::Isometry3d::Identity();
    T_global_2.linear() = q2.normalized().toRotationMatrix();
    T_global_2.translation() = t2;

    // Compute T_1_global (inverse of T_global_1)
    Eigen::Isometry3d T_1_global = T_global_1.inverse();

    // Compute T_1_2 (transformation from tracker 1 to tracker 2)
    Eigen::Isometry3d T_1_2 = T_1_global * T_global_2;

    // Extract the translation components
    vector_12 = T_1_2.translation();

    // Optionally, you can also return the rotation component if needed
}



void ElbowLpCCCVIVE::SendDataMqtt()
{
    _mqtt.publish("sam/wristVelocity_", std::to_string(wristVelocity_));
    _mqtt.publish("sam/elbowVelocity", std::to_string(elbowVelocity_));
    _mqtt.publish("sam/ElbowVelocityRead", std::to_string(elbowVelocityRead_));
    _mqtt.publish("sam/execTime", std::to_string(exec_time));
    _mqtt.publish("sam/deadzoneElbow", std::to_string(deadzoneElbow_));
    _mqtt.publish("sam/deadzoneWrist", std::to_string(deadzoneWrist_));
    _mqtt.publish("sam/cutoffElbow", std::to_string(cutoffFrequencyElbow_));
    _mqtt.publish("sam/cutoffWrist", std::to_string(cutoffFrequencyWrist_));
    _mqtt.publish("sam/gain", std::to_string(controlGain_));
    _mqtt.publish("sam/gainWrist", std::to_string(controlGainWrist_));
    _mqtt.publish("sam/reference_y", std::to_string(y_ref_));
    _mqtt.publish("sam/y_t", std::to_string(y_t_));
    _mqtt.publish("sam/reference_x", std::to_string(x_ref_));
    _mqtt.publish("sam/x_t", std::to_string(x_t_));
    _mqtt.publish("sam/forwardBend", std::to_string(forwardBend_));
    _mqtt.publish("sam/forwardBend_ref", std::to_string(forwardBend_ref_));
    _mqtt.publish("sam/forwardBend_ref2", std::to_string(forwardBend_ref2_));
    _mqtt.publish("sam/sidewaysBend", std::to_string(sidewaysBend_));
    _mqtt.publish("sam/sidewaysBend_ref", std::to_string(sidewaysBend_ref_));
    _mqtt.publish("sam/sidewaysBend_ref2", std::to_string(sidewaysBend_ref2_));
    _mqtt.publish("sam/pitch",std::to_string(pitch_));
    _mqtt.publish("sam/roll",std::to_string(roll_));
    _mqtt.publish("sam/pitch_filtered",std::to_string(pitch_filtered_));
    _mqtt.publish("sam/roll_filtered",std::to_string(roll_filtered_));    
}
