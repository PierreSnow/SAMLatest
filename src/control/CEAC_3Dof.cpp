#include "CEAC_3Dof.h"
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
#define samplingPeriod 0.02

CEAC_3Dof::CEAC_3Dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_3Dof.cpp", samplingPeriod)
    , robot_(robot)
{
    // Initialize VIVE listener
    // checkVIVE_ = check_ptr(robot_->sensors.vive);
    // if(!checkVIVE_) throw std::runtime_error("VIVE Listener not working!");

    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }

    // Check for required components: wrist pronation, hand_rsl, and custom elbow
    if (!check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl) || 
        robot_->joints.elbow_flexion->address() != 0x82) 
    {
        throw std::runtime_error("CEAC 3DOF is missing required components (wrist_pronation, hand_rsl, or custom elbow)");
    }
    _menu->set_code("CEAC3");
    _menu->set_description("CEAC control mode for 2 Dof wrist and custom elbow");
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlGain(temp);});
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristControlGain(temp);});
    _menu->add_item("gws", "Set stabilisation gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristStabGain(temp);});
    _menu->add_item("gwf", "Set gain CEAC WRIST FLEXION (VIVE)", [this](std::string arg){double temp = std::stod(arg); p_flex_=temp;});
    _menu->add_item("gwf2", "Set gain CEAC WRIST FLEXION (IMU x rot)", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristFlexGainSide(temp);});
    _menu->add_item("gwsf", "Set stabilisation gain CEAC WRIST FLEXION", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristFlexStabGain(temp);});
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowDeadzone(temp);});
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristDeadzone(temp);});
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) { double temp = std::stod(arg); lawCEAC_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) { double temp = std::stod(arg); cutoffFrequencyWrist_=temp; });
    _menu->add_item("fw2", "Set cutoff frequency for the wrist 2", [this](std::string arg) { double temp = std::stod(arg); cutoffFrequencyWrist2_=temp; });
    _menu->add_item("fh", "Set cutoff frequency for the hip", [this](std::string arg) { double temp = std::stod(arg); fc_hip_=temp; });
    _menu->add_item("fwf", "Set cutoff frequency for the wrist flexion", [this](std::string arg) { double temp = std::stod(arg); fc_wrist_flex_=temp; });
    _menu->add_item("mode", "Set control mode (1: translation, 2: orientation, 3: combined, 4: button control)", [this](std::string arg) { controlMode_ = std::stoi(arg); });
    _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); emg_handopen_threshold=temp;});
    _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); emg_handclose_threshold=temp;});
    _menu->add_item("ID", "Set VIVE hip tracker ID", [this](std::string arg){int temp = std::stoi(arg); tracker_id=temp;});
    // _menu->add_item("emaskop", "measure emg for new open mask", [this](std::string){setEmgMaskOpen();});
    // _menu->add_item("emaskcl", "measure emg for new close mask", [this](std::string){setEmgMaskClose();});
}

CEAC_3Dof::~CEAC_3Dof()
{
    stop_and_join();
}

bool CEAC_3Dof::setup()
{
    lawCEAC_.setSamplingTime(samplingPeriod);
    robot_->joints.wrist_pronation->set_encoder_position(0);
    if (!robot_->joints.elbow_flexion->is_calibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }
    robot_->sensors.vive->begin(5005); 
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot_->sensors.bnoImu->initDevice();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    //robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;
    
    // --- Robust Initialization Loop (copied from CEAC.cpp) ---
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 10;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        robot_->sensors.vive->update();
        VIVE_data_t current_data = robot_->sensors.vive->get_last_data();
        lawCEAC_.setViveData(current_data);
        //lawCEAC_.get_tracker_pos(tracker_id, hip_pos_ref_);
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

    euler_ref_CEAC_hand_[0] = euler_hand_[0];
    euler_ref_CEAC_hand_[1] = euler_hand_[1];
    euler_ref_CEAC_hand_[2] = euler_hand_[2];
    lawCEAC_.setElbowControlGain(4.0);
    lawCEAC_.setMaxElbowVel(50.0);
    std::cout << "Reference positions initialized successfully" << std::endl;
    startTime_ = clock::now();
    exec_time = samplingPeriod * 0.000001; 
    return true;
}

void CEAC_3Dof::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void CEAC_3Dof::loop(double dt, clock::time_point time)
{
    //// BNO IMU on hand ////
    robot_->sensors.bnoImu->getXYZanglesZeroed(euler_hand_); // actually not euler angles but Twist angles
    // Set forarm orientation to lawVive
    lawCEAC_.setBNO_IMUData(euler_hand_[0], euler_hand_[1], euler_hand_[2]);

    ///// VIVE Tracker on hip ////
    // robot_->sensors.vive->update();
    // VIVE_data_t current_data = robot_->sensors.vive->get_last_data();
    // lawCEAC_.setViveData(current_data);
    // lawCEAC_.get_tracker_pos(tracker_id, hip_pos_);
    // printf("Hip x: %.2f, y: %.2f, z: %.2f\n", hip_pos_[0], hip_pos_[1], hip_pos_[2]);
    lawCEAC_.setWristRotation(robot_->joints.wrist_pronation->pos()); 
    ///// NG IMU on torso ////
    robot_->sensors.torso_ngimu->getXYZanglesZeroed(euler_torso_); // actually not euler angles but Twist angles
    lawCEAC_.setNG_IMUData(euler_torso_[1], euler_torso_[0], euler_torso_[2]);

    lawEMG_.ComputeStates(robot_->sensors.myoband->get_emgs_rms(), hand_action_, wrist_mode_, elbow_mode_, Led_color_);

    lawCEAC_.CEAC_control_Mode_3Dof(elbow_mode_, wrist_mode_, elbow_vel_, wrist_vel_, flex_vel_); 

    lawCEAC_.setExecTime(std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count());
    

    // Set elbow velocity (only do closed loop if necessary since elbow is not backdrivable)
    (std::abs(elbow_vel_) > 0) ? robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_) : robot_->joints.elbow_flexion->forward(0);
    // Set wrist velocity with saturation at 127
    (wrist_vel_ >= 0) ? robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_)) : robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
    (flex_vel_>=0) ? robot_->joints.wrist_flexion->forward(std::min(127.0,flex_vel_)) : robot_->joints.wrist_flexion->backward(std::min(127.0,-flex_vel_));
    if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
    // Set LED color
    robot_->user_feedback.leds->set(Led_color_, 11);
}