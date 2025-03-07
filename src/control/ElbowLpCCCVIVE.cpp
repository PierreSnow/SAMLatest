#include "ElbowLpCCCVIVE.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>
#include <ctime>
#include <random>
#include <map>
#include <map>
#include <string>
#include <cmath> 
#include <algorithm>   
#define samplingPeriod 0.05

ElbowLpCCCVIVE::ElbowLpCCCVIVE(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("ElbowLpCCCVIVE.cpp", samplingPeriod)
    , robot_(robot)
{
    // Initialize VIVE listener
    checkVIVE = check_ptr(robot_->sensors.vive);
    if(!checkVIVE) throw std::runtime_error("VIVE Listener not working!");
    // if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl)) || robot_->joints.elbow_flexion->address() == 0x83) 
    // {
    //     throw std::runtime_error("ElbowLpCCCVIVE is missing components");
    // }

    _menu->set_code("ElCCC");
    _menu->set_description("ElbowLpCCCVIVE control mode");
    //_menu->add_item(robot_->joints.wrist_pronation->menu());
    //_menu->add_item(robot_->joints.hand_rsl->menu());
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
    _menu->add_item("mode", "Set control mode (1: translation, 2: orientation, 3: combined, 4: button control)", [this](std::string arg) { 
        controlMode_ = std::stoi(arg); 
        if (controlMode_==1) controlGain_=-350, deadzoneElbow_=0.01;
        if (controlMode_==3) controlGain_=-450, deadzoneElbow_=0.01;
        std::cout << "controlMode set to " << controlMode_ << " with Gain: " << controlGain_ << " and Deadzone: " << deadzoneElbow_ << std::endl;
    });


    // Initialize actions for wrist and hand
    // wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(40); },  // Turn right (supination)
    //                   [this]() { robot_->joints.wrist_pronation->forward(40); },   // Turn left (pronation)
    //                   [this]() { robot_->joints.wrist_pronation->forward(0); } };  // Stop
    // handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
    //                  [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
    //                  [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop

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
    //robot_->joints.elbow_flexion->set_calibrated(true);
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
    // wristActions_[2]();
    // handActions_[2]();
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
    _output_file.close();
}

void ElbowLpCCCVIVE::loop(double dt, clock::time_point time)
{
    try {
        //handleButtons();
        CheckLimitElbow();
        
        // Add VIVE health check
        static int consecutive_errors = 0;
        static const int MAX_CONSECUTIVE_ERRORS = 5;
        // std::cout<<"Trunk angle: "<<roll_<<std::endl;
        // std::cout<<"ELbow velocity command: "<<elbowVelocity_<<std::endl;
        try {
            switch (controlMode_) {
                case 1:
                    CCC_control_Mode1();
                    break;
                case 2:
                    CCC_control_Mode2();
                    break;
                case 3:
                    CCC_control_Mode3();
                    break;
                case 4:
                    CCC_control_Mode4();
                    break;
                default:
                    CCC_control_Mode2();
                    break;
            }
            consecutive_errors = 0;  // Reset on success
            
        } catch (const std::runtime_error& e) {
            consecutive_errors++;
            std::cerr << "VIVE error: " << e.what() << " (attempt " << consecutive_errors << ")" << std::endl;
            
            if (consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
                robot_->joints.elbow_flexion->forward(0);  // Safety stop
                robot_->joints.wrist_pronation->forward(0);
                robot_->user_feedback.leds->set(LedStrip::red, 11);
                throw std::runtime_error("Multiple consecutive VIVE errors - stopping for safety");
            }
            // Continue with last known good values
        }

        elbow_pos_ = robot_->joints.elbow_flexion->pos();
        exec_time = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();
        SendDataMqtt();
        startTime_ = clock::now();
        
    } catch (const std::exception& e) {
        std::cerr << "Critical error at time " << exec_time << "us: " << e.what() << std::endl;
        robot_->joints.elbow_flexion->forward(0);  // Emergency stop
        robot_->joints.wrist_pronation->forward(0);
        throw;  // Re-throw for proper program termination
    }
}


void ElbowLpCCCVIVE::InitReferencePositions()
{
    // Determine required number of trackers
    unsigned int requiredTrackers = 0;
    if (controlMode_ == 3)
        requiredTrackers = 2;
    else if (controlMode_ == 1 ||controlMode_ == 2)
        requiredTrackers = 1;
    else
        requiredTrackers = 0; // Mode 4

    int attempts = 0;
    VIVE_data_t data;

    while (attempts < 100) {
        robot_->sensors.vive->update();
        data = robot_->sensors.vive->get_last_data();
        if (data.rigidBodies.size() >= requiredTrackers) {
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
    // Mode 4 does not require initialization

    // Initialize the initial roll reference
    initial_roll_reference_ = roll_reference_;
}


void ElbowLpCCCVIVE::CCC_control_Mode1()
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
            robot_->user_feedback.leds->set(LedStrip::purple, 11);
        }
        else
        {
            robot_->user_feedback.leds->set(LedStrip::green, 11);
        }
    }
    else
    {
        elbowVelocity_ = 0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }

    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;
    
    // Disable wrist control in this mode
    robot_->joints.wrist_pronation->forward(0);
}

void ElbowLpCCCVIVE::CCC_control_Mode2()
{
    // Use the first tracker (index 0)
    computeRollPitchYaw(0, pitch_, roll_, yaw_);    
    LowPassFilter(cutoffFrequencyElbow_, roll_, roll_reference_);
    // Ensure the reference posture does not go beyond the initial posture
    if (roll_reference_ <= initial_roll_reference_) roll_reference_ = initial_roll_reference_;
    //std::cout << "Roll: " << roll_ << "Roll reference: " << roll_reference_ << "Initial roll reference: " << initial_roll_reference_ << std::endl;
    LowPassFilter(cutoffFrequencyWrist_, yaw_, yaw_reference_);

    // Calculate and set elbow speed
    double epsilonElbow = roll_ - roll_reference_;

    if (std::abs(epsilonElbow) > deadzoneElbow_)
    {
        elbowVelocity_ = controlGain_ * (epsilonElbow - copysign(deadzoneElbow_, epsilonElbow));
        if(flex_limit_||ext_limit_)
        {
            robot_->user_feedback.leds->set(LedStrip::purple, 11);
        }
        else
        {
            robot_->user_feedback.leds->set(LedStrip::green, 11);
        }
    }
    else
    {
        elbowVelocity_ = 0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }
    if (abs(elbowVelocity_)>35)
    {
        elbowVelocity_=copysign(35,elbowVelocity_);
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;

    // Calculate and set wrist speed
    double epsilonWrist = yaw_ - yaw_reference_;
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
            robot_->user_feedback.leds->set(LedStrip::purple, 11);
        }
        else
        {
            robot_->user_feedback.leds->set(LedStrip::green, 11);
        }
    }
    else
    {
        elbowVelocity_ = 0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;

    // Control wrist based on x-coordinate
    // double epsilonWrist = x_t_ - x_ref_;
    // if (std::abs(epsilonWrist) > deadzoneWrist_)
    // {
    //     wristVelocity_ = controlGainWrist_ * (epsilonWrist - copysign(deadzoneWrist_, epsilonWrist));
    //     uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., std::abs(wristVelocity_) * 1.27));
    //     if (wristVelocity_ > 0)
    //         robot_->joints.wrist_pronation->forward(absVelWrist);
    //     else
    //         robot_->joints.wrist_pronation->backward(absVelWrist);
    // }
    // else
    // {
    //     robot_->joints.wrist_pronation->forward(0);
    // }
}

// EMG button control
void ElbowLpCCCVIVE::CCC_control_Mode4()
{
    std::cout << "Control mode: " << controlMode_ << ". Not yet coded..." <<std::endl;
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

    // Short-term memory for buttons
    static int prevBtn1Value = 1;
    static int prevBtn2Value = 1;
    static int prevBtn3Value = 1;  // HIGH when not pressed

    // Detect falling edges (button press)
    bool btn1Pressed = (btn1Value == 0 && prevBtn1Value == 1);
    bool btn2Pressed = (btn2Value == 0 && prevBtn2Value == 1);
    bool btn3Pressed = (btn3Value == 0 && prevBtn3Value == 1);
    // Detect rising edges (button release)
    bool btn1Released = (btn1Value == 1 && prevBtn1Value == 0);
    bool btn2Released = (btn2Value == 1 && prevBtn2Value == 0);
    bool btn3Released = (btn3Value == 1 && prevBtn3Value == 0);

    // Detect if both buttons 1 and 2 are pressed together
    bool bothButtonsPressed = (btn1Value == 0 && btn2Value == 0 && (prevBtn1Value == 1 || prevBtn2Value == 1));

    if (bothButtonsPressed)
    {
        // Toggle button mode
        buttonMode_++;
        if (buttonMode_ > 7)
            buttonMode_ = 1;

        // Map of button modes to descriptions
        static const std::map<int, std::string> button_dict = {
            {1, "Default hand control"},
            {2, "Adjust Gain (elbow)"},
            {3, "Adjust Cutoff Frequency (elbow)"},
            {4, "Adjust Deadzone (elbow)"},
            {5, "Adjust Gain (wrist)"},
            {6, "Adjust Cutoff Frequency (wrist)"},
            {7, "Adjust Deadzone (wrist)"}
        };

        std::cout << "Button mode changed to " << button_dict.at(buttonMode_) << std::endl;
    }
    else
    {
        // Handle buttons based on the current button mode
        switch (buttonMode_)
        {
            case 1:
                // Mode 1: Default hand control
                if (btn1Pressed) {
                    handActions_[0](); // Open hand
                    std::cout << "Button 1 pressed: Open hand" << std::endl;
                } else if (btn2Pressed) {
                    handActions_[1](); // Close hand
                    std::cout << "Button 2 pressed: Close hand" << std::endl;
                } else if ((btn1Released || btn2Released) && btn1Value == 1 && btn2Value == 1) {
                    handActions_[2](); // Stop hand
                    std::cout << "Buttons released: Stop hand" << std::endl;
                }
                break;

            case 2:
                // Mode 2: Adjust Gain (elbow)
                if (btn1Pressed) {
                    controlGain_ += 0.1;
                    std::cout << "Elbow Gain increased to " << controlGain_ << std::endl;
                } else if (btn2Pressed) {
                    controlGain_ -= 0.1;
                    std::cout << "Elbow Gain decreased to " << controlGain_ << std::endl;
                }
                // Optionally clamp the gain to a reasonable range
                break;

            case 3:
                // Mode 3: Adjust Cutoff Frequency (elbow)
                if (btn1Pressed) {
                    cutoffFrequencyElbow_ += 0.01;
                    std::cout << "Elbow Cutoff frequency increased to " << cutoffFrequencyElbow_ << " Hz" << std::endl;
                } else if (btn2Pressed) {
                    cutoffFrequencyElbow_ -= 0.01;
                    std::cout << "Elbow Cutoff frequency decreased to " << cutoffFrequencyElbow_ << " Hz" << std::endl;
                }
                // Optionally clamp the cutoff frequency between minCutoffFreq and maxCutoffFreq
                if (cutoffFrequencyElbow_ < minCutoffFreq)
                    cutoffFrequencyElbow_ = minCutoffFreq;
                if (cutoffFrequencyElbow_ > maxCutoffFreq)
                    cutoffFrequencyElbow_ = maxCutoffFreq;
                break;

            case 4:
                // Mode 4: Adjust Deadzone (elbow)
                if (btn1Pressed) {
                    deadzoneElbow_ += 1.0;
                    std::cout << "Elbow Deadzone increased to " << deadzoneElbow_ << std::endl;
                } else if (btn2Pressed) {
                    deadzoneElbow_ -= 1.0;
                    if (deadzoneElbow_ < 0)
                        deadzoneElbow_ = 0;
                    std::cout << "Elbow Deadzone decreased to " << deadzoneElbow_ << std::endl;
                }
                break;

            case 5:
                // Mode 5: Adjust Gain (wrist)
                if (btn1Pressed) {
                    controlGainWrist_ += 0.1;
                    std::cout << "Wrist Gain increased to " << controlGainWrist_ << std::endl;
                } else if (btn2Pressed) {
                    controlGainWrist_ -= 0.1;
                    std::cout << "Wrist Gain decreased to " << controlGainWrist_ << std::endl;
                }
                // Optionally clamp the gain to a reasonable range
                break;

            case 6:
                // Mode 6: Adjust Cutoff Frequency (wrist)
                if (btn1Pressed) {
                    cutoffFrequencyWrist_ += 0.01;
                    std::cout << "Wrist Cutoff frequency increased to " << cutoffFrequencyWrist_ << " Hz" << std::endl;
                } else if (btn2Pressed) {
                    cutoffFrequencyWrist_ -= 0.01;
                    std::cout << "Wrist Cutoff frequency decreased to " << cutoffFrequencyWrist_ << " Hz" << std::endl;
                }
                // Optionally clamp the cutoff frequency between minCutoffFreq and maxCutoffFreq
                if (cutoffFrequencyWrist_ < minCutoffFreq)
                    cutoffFrequencyWrist_ = minCutoffFreq;
                if (cutoffFrequencyWrist_ > maxCutoffFreq)
                    cutoffFrequencyWrist_ = maxCutoffFreq;
                break;

            case 7:
                // Mode 7: Adjust Deadzone (wrist)
                if (btn1Pressed) {
                    deadzoneWrist_ += 1.0;
                    std::cout << "Wrist Deadzone increased to " << deadzoneWrist_ << std::endl;
                } else if (btn2Pressed) {
                    deadzoneWrist_ -= 1.0;
                    if (deadzoneWrist_ < 0)
                        deadzoneWrist_ = 0;
                    std::cout << "Wrist Deadzone decreased to " << deadzoneWrist_ << std::endl;
                }
                break;

            default:
                break;
        }
    }

    // Continuously update reference positions while btn3 is pressed (applies to all modes)
    if (btn3Value == 0) {
        // Update reference positions continuously
        x_ref_ = x_t_;
        y_ref_ = y_t_;
        roll_reference_ = roll_;
        yaw_reference_ = yaw_;
        initial_roll_reference_ = roll_reference_;
        // Optionally print message only on falling edge
        if (btn3Pressed) {
            std::cout << "Button 3 pressed: Start updating reference positions and orientations" << std::endl;
        }
    } else if (btn3Released) {
        std::cout << "Button 3 released: Stop updating reference positions and orientations" << std::endl;
    }

    // Update previous button states
    prevBtn1Value = btn1Value;
    prevBtn2Value = btn2Value;
    prevBtn3Value = btn3Value;
}

void ElbowLpCCCVIVE::getVIVEData()
{
    static const int MAX_RETRIES = 10;
    static const auto RETRY_DELAY = std::chrono::milliseconds(10);
    static auto last_successful_update = std::chrono::steady_clock::now();
    static const auto MIN_UPDATE_INTERVAL = std::chrono::milliseconds(16);
    
    // Store last valid data as static to persist between calls
    static bool has_valid_data = false;
    static VIVE_data_t last_valid_data;
    static Eigen::Quaterniond last_q_control;
    static Eigen::Vector3d last_t_control;
    static Eigen::Quaterniond last_q_ref;
    static Eigen::Vector3d last_t_ref;

    auto now = std::chrono::steady_clock::now();
    if (now - last_successful_update < MIN_UPDATE_INTERVAL) {
        return; // Skip update if called too frequently
    }

    for (int retry = 0; retry < MAX_RETRIES; retry++) {
        try {
            robot_->sensors.vive->update();
            auto data = robot_->sensors.vive->get_last_data();

            if (data.rigidBodies.size() < 1) {
                if (retry < MAX_RETRIES - 1) {
                    std::this_thread::sleep_for(RETRY_DELAY);
                    continue;
                }
                if (has_valid_data) {
                    // Use last known good values
                    q_control = last_q_control;
                    t_control = last_t_control;
                    q_ref = last_q_ref;
                    t_ref = last_t_ref;
                    return;
                }
                std::cerr << "No trackers detected and no valid previous data" << std::endl;
                return;
            }

            // Process primary tracker (index 0)
            Eigen::Quaterniond new_q_control(
                data.rigidBodies[0].qw,
                data.rigidBodies[0].qx,
                data.rigidBodies[0].qy,
                data.rigidBodies[0].qz
            );
            
            Eigen::Vector3d new_t_control(
                data.rigidBodies[0].x,
                data.rigidBodies[0].y,
                data.rigidBodies[0].z
            );

            // Update primary tracker data
            q_control = new_q_control.normalized();
            t_control = new_t_control;
            last_q_control = q_control;
            last_t_control = t_control;

            // Process secondary tracker if available (index 1)
            if (data.rigidBodies.size() > 1) {
                Eigen::Quaterniond new_q_ref(
                    data.rigidBodies[1].qw,
                    data.rigidBodies[1].qx,
                    data.rigidBodies[1].qy,
                    data.rigidBodies[1].qz
                );
                
                Eigen::Vector3d new_t_ref(
                    data.rigidBodies[1].x,
                    data.rigidBodies[1].y,
                    data.rigidBodies[1].z
                );

                q_ref = new_q_ref.normalized();
                t_ref = new_t_ref;
                last_q_ref = q_ref;
                last_t_ref = t_ref;
            }

            has_valid_data = true;
            last_successful_update = now;
            last_valid_data = data;
            return;

        } catch (const std::runtime_error& e) {
            if (retry == MAX_RETRIES - 1) {
                if (has_valid_data) {
                    // Use last known good values
                    q_control = last_q_control;
                    t_control = last_t_control;
                    q_ref = last_q_ref;
                    t_ref = last_t_ref;
                    std::cerr << "VIVE communication error, using last valid data" << std::endl;
                    return;
                }
                throw; // Re-throw if we have no valid data to fall back on
            }
            std::this_thread::sleep_for(RETRY_DELAY);
        }
    }
}
void ElbowLpCCCVIVE::ComputeRelativeTransformation(double &x, double &y, double &z)    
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
void ElbowLpCCCVIVE::computeRollPitchYaw(int trackerIndex, double &pitch_output, double &roll_output, double &yaw_output)
{
    // Get VIVE data using existing method
    getVIVEData();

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
void ElbowLpCCCVIVE::CheckLimitElbow()
{
    //std::cout << "Elbow angle: " << robot_->joints.elbow_flexion->pos() << std::endl;
    if (robot_->joints.elbow_flexion->pos()<=-99.0)//robot_->joints.elbow_flexion->get_max_angle())
    {
        flex_limit_ = true;
        //std::cout << "Extension LIMIT !!!" << std::endl;

    }
    else if(robot_->joints.elbow_flexion->pos()>=-1.0)//robot_->joints.elbow_flexion->get_min_angle())
    {
        ext_limit_ = true;
        std::cout << "Flexion LIMIT !!!" << std::endl;
    }
    else
    {
        ext_limit_ = false;
        flex_limit_ = false;
    }
}

void ElbowLpCCCVIVE::SendDataMqtt()
{
    _mqtt.publish("sam/elbowPosition",std::to_string(elbow_pos_));
    _mqtt.publish("sam/elbowVelocity", std::to_string(elbowVelocity_));
    _mqtt.publish("sam/execTime", std::to_string(exec_time));
    _mqtt.publish("sam/deadzoneElbow", std::to_string(deadzoneElbow_));
    _mqtt.publish("sam/cutoffElbow", std::to_string(cutoffFrequencyElbow_));
    _mqtt.publish("sam/gain", std::to_string(controlGain_));
    _mqtt.publish("sam/y_t",std::to_string(y_t_));
    _mqtt.publish("sam/y_ref",std::to_string(y_ref_));
    _mqtt.publish("sam/roll",std::to_string(roll_));
    _mqtt.publish("sam/roll_reference",std::to_string(roll_reference_));   
    _mqtt.publish("sam/mode",std::to_string(controlMode_));
    _mqtt.publish("sam/t1_q1",std::to_string(x_t_));   

    // Add quaternion components
    _mqtt.publish("sam/q_control/w", std::to_string(q_control.w()));
    _mqtt.publish("sam/q_control/x", std::to_string(q_control.x()));
    _mqtt.publish("sam/q_control/y", std::to_string(q_control.y()));
    _mqtt.publish("sam/q_control/z", std::to_string(q_control.z()));
    
    // Add translation components
    _mqtt.publish("sam/t_control/x", std::to_string(t_control.x()));
    _mqtt.publish("sam/t_control/y", std::to_string(t_control.y()));
    _mqtt.publish("sam/t_control/z", std::to_string(t_control.z()));

    // Add reference quaternion components
    _mqtt.publish("sam/q_ref/w", std::to_string(q_ref.w()));
    _mqtt.publish("sam/q_ref/x", std::to_string(q_ref.x()));
    _mqtt.publish("sam/q_ref/y", std::to_string(q_ref.y()));
    _mqtt.publish("sam/q_ref/z", std::to_string(q_ref.z()));

    // Add reference translation components
    _mqtt.publish("sam/t_ref/x", std::to_string(t_ref.x()));
    _mqtt.publish("sam/t_ref/y", std::to_string(t_ref.y()));
    _mqtt.publish("sam/t_ref/z", std::to_string(t_ref.z()));
}
