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
    _menu->add_item("f", "Set cutoff frequency for elbow", [this](std::string arg) {
        try {
            double temp = std::stod(arg);
            if (temp >= minCutoffFreq && temp <= maxCutoffFreq) {
                cutoffFrequency_ = temp;
                std::cout << "Setting cutoffFrequency_ to " << cutoffFrequency_ << " Hz" << std::endl;
            } else {
                std::cout << "Invalid input. Frequency must be between " << minCutoffFreq << " Hz and " << maxCutoffFreq << " Hz." << std::endl;
            }
        } catch (const std::exception& e) {
            std::cout << "Invalid input. Please enter a valid number." << std::endl;
        }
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
    CCC_control();
    exec_time = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();
    //SendDataMqtt();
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

    // Set initial positions
    tracker1_initial_position_ = Eigen::Vector3d(
        data.rigidBodies[0].x,
        data.rigidBodies[0].y,
        data.rigidBodies[0].z
    );
    tracker2_initial_position_ = Eigen::Vector3d(
        data.rigidBodies[1].x,
        data.rigidBodies[1].y,
        data.rigidBodies[1].z
    );

    // Extract yaw angle from the initial orientation (rotation around y-axis)
    double qw = data.rigidBodies[0].qw;
    double qx = data.rigidBodies[0].qx;
    double qy = data.rigidBodies[0].qy;
    double qz = data.rigidBodies[0].qz;

    double siny_cosp = 2.0 * (qw * qy + qx * qz);
    double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    double yaw = std::atan2(siny_cosp, cosy_cosp);

    // Create rotation matrix only around y-axis
    Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitY());
    tracker1_initial_rotation_ = yawAngle.toRotationMatrix();

    // Calculate the vector from tracker 1 to tracker 2
    Eigen::Vector3d vector_12 = tracker2_initial_position_ - tracker1_initial_position_;

    // Transform vector_12 into the local coordinate system of tracker 1
    Eigen::Vector3d local_vector = tracker1_initial_rotation_.transpose() * vector_12;

    // Set reference positions in cm
    reference_x_ = local_vector.x() * 100.0;
    z_ref_ = local_vector.y() * 100.0;  // Initialize z_ref_ with the initial z displacement

    // (No need to initialize filtered_y_displacement_ here)
}


void ElbowLpCCCVIVE::CCC_control()
{
    // Update VIVE data
    robot_->sensors.vive->update();
    VIVE_data_t data = robot_->sensors.vive->get_last_data();

    if (data.rigidBodies.size() < 2)
    {
        std::cerr << "Not enough trackers detected from VIVE data" << std::endl;
        return;
    }

    // Get current positions
    Eigen::Vector3d pos1(
        data.rigidBodies[0].x,
        data.rigidBodies[0].y,
        data.rigidBodies[0].z
    );
    Eigen::Vector3d pos2(
        data.rigidBodies[1].x,
        data.rigidBodies[1].y,
        data.rigidBodies[1].z
    );

    // Extract yaw angle from the current orientation
    double qw = data.rigidBodies[0].qw;
    double qx = data.rigidBodies[0].qx;
    double qy = data.rigidBodies[0].qy;
    double qz = data.rigidBodies[0].qz;

    double siny_cosp = 2.0 * (qw * qy + qx * qz);
    double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    double yaw = std::atan2(siny_cosp, cosy_cosp);

    // Create rotation matrix only around y-axis
    Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitY());
    Eigen::Matrix3d rot1 = yawAngle.toRotationMatrix();

    // Calculate the vector from tracker 1 to tracker 2
    Eigen::Vector3d vector_12 = pos2 - pos1;

    // Transform vector_12 into the local coordinate system of tracker 1
    Eigen::Vector3d local_vector = rot1.transpose() * vector_12;

    // For the wrist, compute x displacement in cm
    double x_displacement = (local_vector.x() * 100.0) - reference_x_;
    std::cout << "x_displacement: " << x_displacement << " cm" << std::endl;

    // For the elbow, compute current z displacement in cm
    double z_t = local_vector.y() * 100.0;
    std::cout << "z_t: " << z_t << " cm" << std::endl;

    // Update z_ref_ using low-pass filter
    LowPassFilter(z_t, z_ref_);
    std::cout << "z_ref: " << z_ref_ << " cm" << std::endl;

    // Calculate elbow speed
    double epsilonElbow = z_t - z_ref_;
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

    // Closed-loop control for elbow
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;

    // Wrist control
    if (std::abs(x_displacement) > deadzoneWrist_)
    {
        wristVelocity_ = controlGainWrist_ * (x_displacement - copysign(deadzoneWrist_, x_displacement));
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


void ElbowLpCCCVIVE::LowPassFilter(double input, double& output)
{
    // Ensure exec_time is in seconds
    double dt = exec_time * 1e-6;  // Convert microseconds to seconds if necessary
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency_);  // Time constant
    const double alpha = dt / (tau + dt);
    output = alpha * input + (1.0 - alpha) * output;
}

// Functions to create rotation matrices around x and y axes
void ElbowLpCCCVIVE::Rotx(double angle, Eigen::Matrix3d& R)
{
    R << 1, 0, 0,
         0, cos(angle), -sin(angle),
         0, sin(angle), cos(angle);
}

void ElbowLpCCCVIVE::Roty(double angle, Eigen::Matrix3d& R)
{
    R << cos(angle), 0, sin(angle),
         0, 1, 0,
         -sin(angle), 0, cos(angle);
}

void ElbowLpCCCVIVE::SendDataMqtt()
{
    _mqtt.publish("sam/x_displacement", std::to_string(wristVelocity_));
    _mqtt.publish("sam/y_displacement", std::to_string(filtered_y_displacement_));
    _mqtt.publish("sam/ElbowVelocity", std::to_string(elbowVelocityRead_));
    _mqtt.publish("sam/execTime", std::to_string(exec_time));
    _mqtt.publish("sam/deadzone", std::to_string(deadzoneElbow_));
    _mqtt.publish("sam/cutoff", std::to_string(cutoffFrequency_));
    _mqtt.publish("sam/gain", std::to_string(controlGain_));
}
