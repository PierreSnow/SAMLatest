#include "CEAC_2Dof.h"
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
#define samplingPeriod 0.04

CEAC_2Dof::CEAC_2Dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_2Dof.cpp", samplingPeriod)
    , robot_(robot)
{
    // Initialize VIVE listener
    // checkVIVE_ = check_ptr(robot_->sensors.vive);
    // if(!checkVIVE_) throw std::runtime_error("VIVE Listener not working!");

    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }

    // Check for required components: wrist pronation, hand_rsl, and custom elbow
    // if (!check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl) || 
    //     robot_->joints.elbow_flexion->address() != 0x83) 
    // {
    //     throw std::runtime_error("CEAC 2DOF is missing required components (wrist_pronation, hand_rsl, or custom elbow)");
    // }
    _menu->set_code("CEAC2");
    _menu->set_description("CEAC control mode for 2 Dof wrist and osmer elbow");
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlGain(temp);});
    _menu->add_item("gs", "Set side gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlSideGain(temp);});
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristControlGain(temp);});
    _menu->add_item("gws", "Set stabilisation gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristStabGain(temp);});
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowDeadzone(temp);});
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristDeadzone(temp);});
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) { double temp = std::stod(arg); lawCEAC_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) { double temp = std::stod(arg); cutoffFrequencyWrist_=temp; });
    // _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    // _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    // _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); emg_handopen_threshold=temp;});
    // _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); emg_handclose_threshold=temp;});
    // _menu->add_item("emaskop", "measure emg for new open mask", [this](std::string){setEmgMaskOpen();});
    // _menu->add_item("emaskcl", "measure emg for new close mask", [this](std::string){setEmgMaskClose();});
}

CEAC_2Dof::~CEAC_2Dof()
{
    stop_and_join();
}

bool CEAC_2Dof::setup()
{
    lawCEAC_.setSamplingTime(samplingPeriod);
    robot_->joints.wrist_pronation->set_encoder_position(0);
    if (!robot_->joints.elbow_flexion->is_calibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(4000));
    }
    robot_->sensors.vive->begin(5005); 
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot_->sensors.bnoImu->initDevice();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    //robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;
    lawCEAC_.setElbowControlGain(-4.0);
    lawCEAC_.setElbowControlSideGain(0.0);
    lawCEAC_.setMaxElbowVel(35.0);
    lawCEAC_.setWristControlGain(4.0);
    lawCEAC_.setWristStabGain(4.0);
    
    // --- Robust Initialization Loop (copied from CEAC.cpp) ---
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 10;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        robot_->sensors.vive->update();
        robot_->sensors.bnoImu->tare();  // My new tare function just using a inverse quaternion to zero the orientation
        robot_->sensors.torso_ngimu->tare();
        robot_->sensors.torso_ngimu->get_euler(euler_ref_CEAC_torso_);
        lawCEAC_.setNG_IMUData(euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[2]);
        initialized = lawCEAC_.InitReferencePositions(); 
        
        if (!initialized) {
            std::cout << "Failed to initialize VIVE or NG IMU reference positions (Attempt " << init_attempts + 1 << "/" << MAX_INIT_ATTEMPTS << "). Retrying..." << std::endl;
            //std::this_thread::sleep_for(std::chrono::milliseconds(100));
            init_attempts++;
        }
    }
    
    if (!initialized) {
        std::cout << "Failed to initialize VIVE reference positions after " << MAX_INIT_ATTEMPTS << " attempts. Check VIVE system and tracker visibility." << std::endl;
        return false;
    }
    double euler_temp[3];
    robot_->sensors.bnoImu->getEulerZYXZeroed(euler_temp);
    euler_hand_[0] = euler_temp[0];                   // Roll
    euler_hand_[1] = euler_temp[1];                   // Pitch
    euler_hand_[2] = euler_temp[2];                   // Yaw

    // euler_ref_CEAC_hand_[0] = euler_hand_[0];
    // euler_ref_CEAC_hand_[1] = euler_hand_[1];
    // euler_ref_CEAC_hand_[2] = euler_hand_[2];
    std::cout << "Reference positions initialized successfully" << std::endl;
    startTime_ = clock::now();
    exec_time = samplingPeriod * 0.000001; 
    return true;
}

void CEAC_2Dof::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::red, 11);
}

void CEAC_2Dof::loop(double dt, clock::time_point time)
{
    //// BNO IMU on hand ////
    robot_->sensors.bnoImu->getXYZanglesZeroed(euler_hand_); // actually not euler angles but Twist angles
    // Set forarm orientation to lawVive
    lawCEAC_.setBNO_IMUData(euler_hand_[0], euler_hand_[2], euler_hand_[1]);

    ///// NG IMU on torso /////
    robot_->sensors.torso_ngimu->getXYZanglesZeroed(euler_torso_); // actually not euler angles but Twist angles
    lawCEAC_.setNG_IMUData(euler_torso_[1], euler_torso_[0], euler_torso_[2]);

    // lawEMG_.ComputeStates(robot_->sensors.myoband->get_emgs_rms(), hand_action_, wrist_mode_, elbow_mode_, Led_color_);
    if(wrist_mode_ == WristMode::STAB) lawCEAC_.setWristRotation(robot_->joints.wrist_pronation->pos()); // only send if needed to avoid unnecessary communication with the roboClaw
    else lawCEAC_.setWristRotation(0);
    if(previous_elbow_mode_ == ElbowMode::CECC && elbow_mode_ != ElbowMode::CECC) lawCEAC_.resetTorsoReference();
    lawCEAC_.CEAC_control_Mode1(elbow_mode_, wrist_mode_, elbow_vel_, wrist_vel_);

    if (previous_elbow_mode_ != elbow_mode_) robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    if (previous_wrist_mode_ != wrist_mode_) robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
    if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
    // if (hand_action_==HandAction::STOP) robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 2, 4);
    
    lawCEAC_.setExecTime(std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count());
    
    // Set elbow velocity (only do closed loop if necessary since elbow is not backdrivable)
    robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    // Set wrist velocity with saturation at 127
    (wrist_vel_ >= 0) ? robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_)) : robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
    // Set LED color
    robot_->user_feedback.leds->set(Led_color_, 11);
    previous_elbow_mode_ = elbow_mode_;
    previous_wrist_mode_ = wrist_mode_;
}