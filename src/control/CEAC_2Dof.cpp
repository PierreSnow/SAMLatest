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
    _menu->set_description("CEAC control mode for 1 Dof wrist and osmer elbow");
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlGain(temp);});
    _menu->add_item("gs", "Set side gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlSideGain(temp);});
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristControlGain(temp);});
    _menu->add_item("gw2", "Set gain CEAC WRIST torso induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristControlSideGain(temp);});
    _menu->add_item("gws", "Set stabilisation gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristStabGain(temp);});
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowDeadzone(temp);});
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristDeadzone(temp);});
    _menu->add_item("dw2", "Set deadzone CEAC WRIST torso induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristDeadzoneTorso(temp);});

    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) { double temp = std::stod(arg); lawCEAC_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) { double temp = std::stod(arg); lawCEAC_.setWristCutoffFrequency(temp); });
    // _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    // _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); lawEMG_.setEmgThreshOpen(temp);});
    _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); lawEMG_.setEmgThreshClose(temp);});
    _menu->add_item("thco", "Set short Cocontr Thresh", [this](std::string arg){double temp = std::stod(arg); lawEMG_.setEmgThreshCocontrShort(temp);});
    _menu->add_item("thho", "Set hold Cocontr Thresh", [this](std::string arg){double temp = std::stod(arg); lawEMG_.setEmgThreshCocontrHold(temp);});

    // _menu->add_item("emaskop", "measure emg for new open mask", [this](std::string){lawEMG_.setEmgMaskOpen();});
    // _menu->add_item("emaskcl", "measure emg for new close mask", [this](std::string){lawEMG_.setEmgMaskClose();});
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
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    }
    //robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;
    elbow_pos_=robot_->joints.elbow_flexion->pos();
    lawCEAC_.setElbowControlGain(-4.0);
    lawCEAC_.setElbowControlSideGain(4.0);
    lawCEAC_.setMaxElbowVel(35.0);
    lawCEAC_.setWristControlGain(4.0);
    lawCEAC_.setWristStabGain(4.0);
    
    // --- Robust Initialization Loop (copied from CEAC.cpp) ---²
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 10;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        robot_->sensors.bnoImu->initDevice();
        robot_->sensors.bnoImu->tare();
        robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_);
        lawCEAC_.setBNO_IMUData(euler_hand_[0], euler_hand_[1], euler_hand_[2]);
        robot_->sensors.torso_ngimu->tare();
        robot_->sensors.torso_ngimu->get_euler(euler_ref_CEAC_torso_);
        lawCEAC_.setNG_IMUData(euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[2]);
        float q_torso[4]; 
        robot_->sensors.torso_ngimu->get_quat(q_torso);
        lawCEAC_.SetTorsoQuat(q_torso[0], q_torso[1], q_torso[2], q_torso[3]); // w,x,y,z
        // world←forearm quaternion
        double q_forearm[4];
        robot_->sensors.bnoImu->getQuat(q_forearm);
        lawCEAC_.SetForearmQuat(q_forearm[0], q_forearm[1], q_forearm[2], q_forearm[3]); // w,x,y,z

        lawCEAC_.ShoulderCalibrateQuat(elbow_pos_);
        initialized = lawCEAC_.InitReferencePositions(); 
        
        if (!initialized) {
            std::cout << "Failed to initialize NG IMU reference positions (Attempt " << init_attempts + 1 << "/" << MAX_INIT_ATTEMPTS << "). Retrying..." << std::endl;
            //std::this_thread::sleep_for(std::chrono::milliseconds(100));
            init_attempts++;
        }
    }
    
    if (!initialized) {
        std::cout << "Failed to initialize NG IMU reference positions after " << MAX_INIT_ATTEMPTS << " attempts. Check if IMU on the torso is turned on and connected." << std::endl;
        return false;
    }
    

    startTime_ = clock::now();
    return true;
}

void CEAC_2Dof::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::red, 11);
    std::cout << "CEAC 2Dof cleanup done. Program stopped." << std::endl;
}

void CEAC_2Dof::loop(double dt, clock::time_point time)
{
    //// BNO IMU on hand ////
    robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_); // actually not euler angles but Twist angles
    lawCEAC_.setBNO_IMUData(euler_hand_[0], euler_hand_[1], euler_hand_[2]);

    ///// NG IMU on torso /////
    robot_->sensors.torso_ngimu->get_euler(euler_torso_); 
    float euler_torso_temp[3];
    robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
    euler_torso_[2] = euler_torso_temp[2];
    lawCEAC_.setNG_IMUData(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    
    // world←torso quaternion (w,x,y,z)
    float q_torso[4]; 
    robot_->sensors.torso_ngimu->get_quat(q_torso);
    lawCEAC_.SetTorsoQuat(q_torso[0], q_torso[1], q_torso[2], q_torso[3]); // w,x,y,z
    // world←forearm quaternion
    double q_forearm[4];
    robot_->sensors.bnoImu->getQuat(q_forearm);
    lawCEAC_.SetForearmQuat(q_forearm[0], q_forearm[1], q_forearm[2], q_forearm[3]); // w,x,y,z

    try {
        emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();
        lawEMG_.ComputeStates(emgs_rms_, hand_action_, wrist_mode_, elbow_mode_, Led_color_);
    } catch (const std::exception& e) {
        emgs_rms_ = std::vector<int32_t>(8, 0); // If myoband not connected, set emg to zero
        std::cerr << "Myoband not connected." << std::endl;
    }
    if(wrist_mode_ == WristMode::STAB) lawCEAC_.setWristRotation(robot_->joints.wrist_pronation->pos()); // only send if needed to avoid unnecessary communication with the roboClaw
    else lawCEAC_.setWristRotation(0);
    if(previous_elbow_mode_ == ElbowMode::CECC && elbow_mode_ != ElbowMode::CECC) lawCEAC_.resetTorsoReference();
    lawCEAC_.CEAC_control_Mode_2Dof(elbow_mode_, wrist_mode_, elbow_vel_, wrist_vel_);

    if (previous_elbow_mode_ != elbow_mode_) robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    if (previous_wrist_mode_ != wrist_mode_) robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ),lawCEAC_.resetWristReference();
    if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
    // if (hand_action_==HandAction::STOP) robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 2, 4);
    
    lawCEAC_.setExecTime(std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count());
    
    // Set elbow velocity (only do closed loop if necessary since elbow is not backdrivable)
    robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    // Set wrist velocity with saturation at 127
    (wrist_vel_ >= 0) ? robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_)) : robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
    // Set LED color

    previous_elbow_mode_ = elbow_mode_;
    previous_wrist_mode_ = wrist_mode_;

    if (elbow_pos_ <= robot_->joints.elbow_flexion->get_min_angle() || elbow_pos_ >= robot_->joints.elbow_flexion->get_max_angle()) elbow_vel_ = 0; // safety stop if limits reached
    elbow_pos_ += elbow_vel_ * samplingPeriod; // simple integration for elbow position estimation to avoid crashing roboclaw
    // every 100th loop, set the elbow position to avoid drift
    static int loop_counter = 0;
    loop_counter++;
    if (loop_counter >= 10) {
        loop_counter = 0;
        elbow_pos_ = robot_->joints.elbow_flexion->pos();
    }
    if ((std::abs(elbow_vel_)>0)||(std::abs(wrist_vel_)>0))
    {
        if ((std::abs(elbow_vel_)>0)&&(std::abs(wrist_vel_)==0)) Led_color_= LedStrip::green;
        else if ((std::abs(elbow_vel_)==0)&&(std::abs(wrist_vel_)>0)) Led_color_= LedStrip::yellow;
        else Led_color_= LedStrip::purple;

    }
    else Led_color_= LedStrip::red;
    robot_->user_feedback.leds->set(Led_color_, 11);
    // lawCEAC_.compute_shoulder_angles(elbow_pos_,shoulder_abduction_,shoulder_flexion_,shoulder_rotation_);
    printf("elbow position: %.0f, trunk_flexion = %.0f, trunk_lateral_bending = %.0f, forarm_rotation = %.0f\n", elbow_pos_, lawCEAC_.getTorsoRoll(), lawCEAC_.getTorsoPitch(), lawCEAC_.getHandRoll());
    // printf("elbow_angle = %.0f, shoulder_abduction = %.0f, shoulder_flexion = %.0f, shoulder_rotation = %.0f\n", elbow_pos_, shoulder_abduction_, shoulder_flexion_, shoulder_rotation_);

    SendDataMqtt();
}
void CEAC_2Dof::SendDataMqtt()
{   
    // conventions for MQTT messages (modes):
    // 1: CEAC
    // -1: CECC
    // -10: OFF
    // 5: CCC
    // 0: STAB

    // Myoband EMG Data
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms_[i]));
    }
    _mqtt.publish("sam/emg_sum", std::to_string(emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2] + emgs_rms_[3] + emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6] + emgs_rms_[7]));
    int emg_thresh_open, emg_thresh_close, emg_thresh_cocontr_short, emg_thresh_cocontr_hold;
    lawEMG_.getEMGThresholds(emg_thresh_open, emg_thresh_close, emg_thresh_cocontr_short, emg_thresh_cocontr_hold);
    _mqtt.publish("sam/emg_thresh_open", std::to_string(emg_thresh_open)); // emg threshold for cocontraction
    _mqtt.publish("sam/emg_thresh_close", std::to_string(emg_thresh_close));
    _mqtt.publish("sam/emg_thresh_cocontr_short", std::to_string(emg_thresh_cocontr_short));
    _mqtt.publish("sam/emg_thresh_cocontr_hold", std::to_string(emg_thresh_cocontr_hold));

    // IMU Data
    _mqtt.publish("sam/imu_trunk_roll", std::to_string(lawCEAC_.getTorsoRoll()));
    _mqtt.publish("sam/imu_trunk_roll_initial", std::to_string(lawCEAC_.getTorsoInitialRoll()));
    _mqtt.publish("sam/imu_trunk_roll_ref", std::to_string(lawCEAC_.getTorsoReferenceRoll()));
    _mqtt.publish("sam/imu_trunk_pitch", std::to_string(lawCEAC_.getTorsoPitch()));
    _mqtt.publish("sam/imu_trunk_pitch_ref", std::to_string(lawCEAC_.getTorsoReferencePitch()));
    _mqtt.publish("sam/imu_trunk_yaw", std::to_string(lawCEAC_.getTorsoYaw()));
    _mqtt.publish("sam/imu_trunk_yaw_ref", std::to_string(lawCEAC_.getTorsoReferenceYaw()));
    _mqtt.publish("sam/imu_bno_roll", std::to_string(lawCEAC_.getHandRoll()));
    _mqtt.publish("sam/imu_bno_roll_ref", std::to_string(lawCEAC_.getHandReferenceRoll()));
    _mqtt.publish("sam/imu_bno_pitch", std::to_string(lawCEAC_.getHandPitch()));
    _mqtt.publish("sam/imu_bno_pitch_ref", std::to_string(lawCEAC_.getHandReferencePitch()));
    _mqtt.publish("sam/imu_bno_yaw", std::to_string(lawCEAC_.getHandYaw()));
    _mqtt.publish("sam/imu_bno_yaw_ref", std::to_string(lawCEAC_.getHandReferenceYaw()));

    // Control Gains
    _mqtt.publish("sam/gain_elbow_forward", std::to_string(lawCEAC_.getControlGainForwardBendElbow()));
    _mqtt.publish("sam/gain_elbow_side", std::to_string(lawCEAC_.getControlGainSideBendElbow()));
    _mqtt.publish("sam/gain_wrist_side", std::to_string(lawCEAC_.getControlGainSideBendWrist()));
    _mqtt.publish("sam/gain_wrist", std::to_string(lawCEAC_.getControlGainWrist()));
    _mqtt.publish("sam/gain_prono_stab", std::to_string(lawCEAC_.getPronoStabGain()));

    // Deadzones
    _mqtt.publish("sam/deadzone_elbow", std::to_string(lawCEAC_.getDeadzoneElbow()));
    _mqtt.publish("sam/deadzone_wrist", std::to_string(lawCEAC_.getDeadzoneWrist()));

    // Cutoff Frequencies
    _mqtt.publish("sam/cutoff_freq_elbow_forward", std::to_string(lawCEAC_.getCutoffFrequencyElbowForwardBend()));
    _mqtt.publish("sam/cutoff_freq_wrist", std::to_string(lawCEAC_.getCutoffFrequencyWrist()));
    _mqtt.publish("sam/cutoff_freq_wrist_torso", std::to_string(lawCEAC_.getCutoffFrequencyWristSideBend()));

    // joint Outputs
    _mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
    _mqtt.publish("sam/elbow_pos", std::to_string(elbow_pos_));
        _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));


    switch (hand_action_) {
    case HandAction::OPEN:
        _mqtt.publish("sam/hand_mode", std::to_string(1));
        break;
    case HandAction::CLOSE:
        _mqtt.publish("sam/hand_mode", std::to_string(0));
        break;
    }    
    switch (elbow_mode_) {
    case ElbowMode::CEAC:
        _mqtt.publish("sam/elbow_mode", std::to_string(5));
        break;
    case ElbowMode::CCC:
        _mqtt.publish("sam/elbow_mode", std::to_string(1));
        break;
    case ElbowMode::CECC:
        _mqtt.publish("sam/elbow_mode", std::to_string(-1));
        break;
    }    
    switch (wrist_mode_)
    {
    case WristMode::CEAC:
        _mqtt.publish("sam/wrist_mode", std::to_string(1));
        break;
    case WristMode::STAB:
        _mqtt.publish("sam/wrist_mode", std::to_string(-1));
        break;
    }
}
