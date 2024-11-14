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
    _menu->add_item("mode", "Set control mode (1: translation, 2: orientation, 3: combined, 4: button control)", [this](std::string arg) { 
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
    handleButtons(); // Always handle buttons
    CheckLimitElbow();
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
        case 4:
            CCC_control_Mode4();
            break;
        default:
            CCC_control_Mode2();
            break;
    }

    exec_time = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();
    SendDataMqtt();
    startTime_ = clock::now();
}


void ElbowLpCCCVIVE::InitReferencePositions()
{
    // Determine required number of trackers
    int requiredTrackers = 0;
    if (controlMode_ == 1 || controlMode_ == 3)
        requiredTrackers = 2;
    else if (controlMode_ == 2)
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
    if (controlMode_ == 1 || controlMode_ == 3) {
        // Compute the relative transformation
        Eigen::Vector3d vector_12;
        ComputeRelativeTransformation(data, vector_12);

        // Set reference positions in cm
        x_ref_ = vector_12.x() * 100.0;
        y_ref_ = vector_12.y() * 100.0;
        z_dist_trackers_ = std::abs(data.rigidBodies[0].y - data.rigidBodies[1].y) * 100.0;

        // Initialize reference orientations
        computePitchRollYaw(data, 1, pitch_reference_, roll_reference_, yaw_reference_);
    } else if (controlMode_ == 2) {
        // Initialize reference orientation using the first tracker
        computePitchRollYaw(data, 0, pitch_reference_, roll_reference_, yaw_reference_);
    }
    // Mode 4 does not require initialization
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

    if (data.rigidBodies.size() < 1)
    {
        std::cerr << "Not enough trackers detected from VIVE data" << std::endl;
        return;
    }

    // Use the first tracker (index 0)
    computePitchRollYaw(data, 0, pitch_, roll_, yaw_);    
    //computePitchRoll(data, 0, pitch_, roll_);
    //yaw_=0;

    // Low-pass filter the rotations
    LowPassFilter(cutoffFrequencyElbow_, roll_, roll_reference_);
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
        // Update VIVE data
    robot_->sensors.vive->update();
    VIVE_data_t data = robot_->sensors.vive->get_last_data();

    if (data.rigidBodies.size() < 2)
    {
        std::cerr << "Not enough trackers detected from VIVE data" << std::endl;
        return;
    }
    computePitchRollYaw(data,0, pitch_, roll_,yaw_);
    // Compute the relative transformation
    Eigen::Vector3d vector_12;
    ComputeRelativeTransformation(data, vector_12);

    // Calculate forward bend angle
    y_t_ = vector_12.y() * 100.0; 
    
    LowPassFilter(cutoffFrequencyElbow_,y_t_, y_ref_);
    forwardBend_ = atan2(y_t_,z_dist_trackers_);
    forwardBend_ = forwardBend_*0.8+yaw_*0.2;
    LowPassFilter(cutoffFrequencyElbow_, forwardBend_,forwardBend_ref2_); // angle is lowpassed    

    double epsilonElbow = forwardBend_ - forwardBend_ref2_;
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
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    elbowVelocityRead_ = elbowVelocity_;
    
    // Calculate sideways bend angle
    x_t_ = vector_12.x() * 100.0;
    LowPassFilter(cutoffFrequencyWrist_,x_t_, x_ref_);
    sidewaysBend_ = atan2(x_t_,z_dist_trackers_);
    sidewaysBend_ = sidewaysBend_*0.2+0.8*roll_; 
    LowPassFilter(cutoffFrequencyElbow_, sidewaysBend_,sidewaysBend_ref2_); // angle is lowpassed    

    // Calculate and set wrist speed
    double epsilonWrist = sidewaysBend_-sidewaysBend_ref2_;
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

// elbow control by buttons
void ElbowLpCCCVIVE::CCC_control_Mode4()
{
    int btn1Value = robot_->btn1;
    int btn2Value = robot_->btn2;

    static int prevBtn1Value = 1;
    static int prevBtn2Value = 1;

    // Detect falling edges (button press)
    bool btn1Pressed = (btn1Value == 0 && prevBtn1Value == 1);
    bool btn2Pressed = (btn2Value == 0 && prevBtn2Value == 1);
    // Detect rising edges (button release)
    bool btn1Released = (btn1Value == 1 && prevBtn1Value == 0);
    bool btn2Released = (btn2Value == 1 && prevBtn2Value == 0);

    // Move elbow based on button states
    if (btn1Value == 0 && btn2Value == 1) {
        // Button 1 is held down
        elbowVelocity_ = 30; // Adjust speed as needed
        if (btn1Pressed) {
            std::cout << "Button 1 pressed: Elbow moving forward" << std::endl;
        }
    } else if (btn1Value == 1 && btn2Value == 0) {
        // Button 2 is held down
        elbowVelocity_ = -30;
        if (btn2Pressed) {
            std::cout << "Button 2 pressed: Elbow moving backward" << std::endl;
        }
    } else {
        // No buttons are held down
        elbowVelocity_ = 0;
        if (btn1Released || btn2Released) {
            std::cout << "Buttons released: Elbow stopped" << std::endl;
        }
    }

    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);

    // Update previous button states
    prevBtn1Value = btn1Value;
    prevBtn2Value = btn2Value;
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
                // Continuously update reference positions while btn3 is pressed
                if (btn3Value == 0) {
                    // Update reference positions continuously
                    x_ref_ = x_t_;
                    y_ref_ = y_t_;
                    roll_reference_ = roll_;
                    yaw_reference_ = yaw_;
                    // Optionally print message only on falling edge
                    if (btn3Pressed) {
                        std::cout << "Button 3 pressed: Start updating reference positions and orientations" << std::endl;
                    }
                } else if (btn3Released) {
                    std::cout << "Button 3 released: Stop updating reference positions and orientations" << std::endl;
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

    // Update previous button states
    prevBtn1Value = btn1Value;
    prevBtn2Value = btn2Value;
    prevBtn3Value = btn3Value;
}

void ElbowLpCCCVIVE::ComputeRelativeTransformation(const VIVE_data_t& data, Eigen::Vector3d& vector_12)
{
    if (data.rigidBodies.size() < 2)
    {
        std::cerr << "Not enough trackers to compute relative transformation." << std::endl;
        return;
    }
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
void ElbowLpCCCVIVE::computePitchRollYaw(const VIVE_data_t& data, int trackerIndex, double &pitch_output, double &roll_output, double &yaw_output)
{
    // Check if trackerIndex is valid
    if (trackerIndex >= data.rigidBodies.size())
    {
        std::cerr << "Invalid tracker index: " << trackerIndex << std::endl;
        return;
    }

    double qw = data.rigidBodies[trackerIndex].qw;
    double qx = data.rigidBodies[trackerIndex].qx;
    double qy = data.rigidBodies[trackerIndex].qy;
    double qz = data.rigidBodies[trackerIndex].qz;

    // Normalize the quaternion
    double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    qw /= norm;
    qx /= norm;
    qy /= norm;
    qz /= norm;

    // Compute Euler angles in XYZ sequence (roll, pitch, yaw)
    double t0 = 2.0 * (qw * qx + qy * qz);
    double t1 = 1.0 - 2.0 * (qx * qx + qy * qy);
    double roll = std::atan2(t0, t1);

    double t2 = 2.0 * (qw * qy - qz * qx);
    t2 = std::clamp(t2, -1.0, 1.0);
    double pitch = std::asin(t2);

    double t3 = 2.0 * (qw * qz + qx * qy);
    double t4 = 1.0 - 2.0 * (qy * qy + qz * qz);
    double yaw = std::atan2(t3, t4);

    // Convert radians to degrees
    roll_output = roll * (180.0 / M_PI);   // Roll (X-axis rotation)
    pitch_output = pitch * (180.0 / M_PI); // Pitch (Y-axis rotation)
    yaw_output = yaw * (180.0 / M_PI);     // Yaw (Z-axis rotation)
}
void ElbowLpCCCVIVE::computePitchRoll(const VIVE_data_t& data, int trackerIndex, double &pitch_output, double &roll_output)
{
    // Check if trackerIndex is valid
    if (trackerIndex >= data.rigidBodies.size())
    {
        std::cerr << "Invalid tracker index: " << trackerIndex << std::endl;
        return;
    }

    double qw = data.rigidBodies[trackerIndex].qw;
    double qx = data.rigidBodies[trackerIndex].qx;
    double qy = data.rigidBodies[trackerIndex].qy;
    double qz = data.rigidBodies[trackerIndex].qz;

    // Normalize the quaternion
    double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    qw /= norm;
    qx /= norm;
    qy /= norm;
    qz /= norm;

    // Compute the elements of the rotation matrix's third column (gravity vector in sensor frame)
    // These are the direction cosines between the sensor's axes and the global Z-axis
    double R_02 = 2.0 * (qx * qz + qw * qy);
    double R_12 = 2.0 * (qy * qz - qw * qx);
    double R_22 = qw * qw - qx * qx - qy * qy + qz * qz;

    // Compute roll (rotation around X-axis)
    double roll = std::atan2(R_12, R_22);

    // Compute pitch (rotation around Y-axis)
    double pitch = std::atan2(-R_02, std::sqrt(R_12 * R_12 + R_22 * R_22));

    // Convert radians to degrees
    roll_output = roll * (180.0 / M_PI);
    pitch_output = pitch * (180.0 / M_PI);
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
        //std::cout << "Flexion LIMIT !!!" << std::endl;
    }
    else
    {
        ext_limit_ = false;
        flex_limit_ = false;
    }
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
    _mqtt.publish("sam/yaw",std::to_string(yaw_));
    _mqtt.publish("sam/roll",std::to_string(roll_));
    _mqtt.publish("sam/yaw_reference",std::to_string(yaw_reference_));
    _mqtt.publish("sam/roll_reference",std::to_string(roll_reference_));   
    _mqtt.publish("sam/mode",std::to_string(controlMode_)); 
}
