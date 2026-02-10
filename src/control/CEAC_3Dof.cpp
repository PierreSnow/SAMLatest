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
#define samplingPeriod 0.04

CEAC_3Dof::CEAC_3Dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_3Dof.cpp", samplingPeriod)
    , robot_(robot)
{

    // if (!check_ptr(robot_->sensors.bnoImu)) {
    //     throw std::runtime_error("Test BNO is missing components");
    // }
    _menu->set_code("CEAC3");
    _menu->set_description("CEAC control mode for FAST ARM 1.1 (1-Dof Wrist + elbow + shoulder)");
    _menu->add_item("pg", "Print gains.", [this](std::string) { lawCEAC_.printGains(); });

    _menu->add_item("g1", "Set gain CEAC ELBOW forward bend induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainForwardBendElbow(temp);});
    _menu->add_item("g2", "Set gain CEAC ELBOW side bend induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainSideBendElbow(temp);});
    _menu->add_item("g3", "Set gain CEAC WRIST side bend induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainSideBendWrist(temp);});
    _menu->add_item("g4", "Set gain CEAC WRIST forearm induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainForearmWrist(temp);});
    _menu->add_item("g5", "Set gain CEAC Shoulder torso induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainShoulder(temp);});

    
    _menu->add_item("d1", "Set deadzone ELBOW forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForwardBendElbow(temp);});
    _menu->add_item("d2", "Set deadzone WRIST forearm", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForearmWrist(temp);});
    _menu->add_item("d3", "Set deadzone WRIST side bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneSideBendWrist(temp);});
    // _menu->add_item("d2", "Set deadzone ELBOW side bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneSideBendElbow(temp);});
    // _menu->add_item("d4", "Set deadzone WRIST forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForwardBendWrist(temp);});

    _menu->add_item("f1", "Set cutoff frequency forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyForwardBend(temp);});
    _menu->add_item("f2", "Set cutoff frequency lateral bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyLateralBend(temp);});
    _menu->add_item("f3", "Set cutoff frequency forearm", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyForearm(temp);});

    
}

CEAC_3Dof::~CEAC_3Dof()
{
    stop_and_join();
}

bool CEAC_3Dof::setup()
{
    lawCEAC_.setSamplingTime(samplingPeriod);
    if (!robot_->joints.shoulder_rotation->isCalibrated())
    {
        robot_->joints.shoulder_rotation->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    }
    robot_->joints.shoulder_rotation->setEncoderZero(); //Manual calibration for shoulder necessary
    if (!robot_->joints.elbow_flexion->isCalibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        while (!robot_->joints.elbow_flexion->isCalibrated()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    //robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;
    
    // --- Robust Initialization Loop (copied from CEAC.cpp) ---²
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 10;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        // INIT BNO (forearm)
        robot_->sensors.bnoImu->initDevice();
        robot_->sensors.bnoImu->tare();
        robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_);
        lawCEAC_.setBNO_IMUData(euler_hand_[0], euler_hand_[1], euler_hand_[2]);
        // INIT NGIMU (torso)
        robot_->sensors.torso_ngimu->tare();
        robot_->sensors.torso_ngimu->get_euler(euler_ref_CEAC_torso_);
        lawCEAC_.setNG_IMUData(euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[2]);
        // INIT ALL REFERENCES (forearm + torso)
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

void CEAC_3Dof::cleanup()
{
    robot_->joints.wrist_pronation->setCurrent(0);
    robot_->joints.shoulder_rotation->setCurrent(0);
    robot_->joints.elbow_flexion->setVelocity(0);
    // robot_->user_feedback.leds->set(LedStrip::red, 11);
    std::cout << "CEAC 3Dof cleanup done. Program stopped." << std::endl;
}

void CEAC_3Dof::loop(double dt, clock::time_point time)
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

    // emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();
    // lawEMG_.ComputeStates(emgs_rms_, hand_action_, wrist_mode_, elbow_mode_, Led_color_);


    // Update wrist positon for closed control loop for stab ///
    lawCEAC_.updateWristPosition(robot_->joints.wrist_pronation->getPosition()); 
    // Call control law to get elbow and wirst velocities
    lawCEAC_.CEAC_control_Mode_3Dof(elbow_mode_, wrist_mode_, shoulder_vel_,elbow_vel_, wrist_vel_);    
    // set execution time for filters
    lawCEAC_.setExecTime(samplingPeriod);
    
    robot_->joints.shoulder_rotation->setVelocitySafe(shoulder_vel_);
    robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_);
    robot_->joints.wrist_pronation->setVelocity(wrist_vel_);

    if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);

    // Set LED color
    // robot_->user_feedback.leds->set(Led_color_, 11);
    // printf("Elbow velocity: %.0f (%.0f), Current in mAh: %.0f\n", robot_->joints.elbow_flexion->getVelocity(), elbow_vel_,robot_->joints.elbow_flexion->getCurrent());
    // printf("Hand roll: %.2f (ref: %.2f), Hand pitch: %.2f (ref: %.2f), Hand yaw: %.2f (ref: %.2f), Torso roll: %.2f (ref: %.2f)\n", euler_hand_[0], lawCEAC_.getRollForearmReference(), euler_hand_[1], lawCEAC_.getPitchForearmReference(), euler_hand_[2], lawCEAC_.getYawForearmReference(), euler_torso_[0], lawCEAC_.getRollTorsoReference());

    // printf("Hand yaw: %.2f, Torso yaw: %.2f \n", euler_hand_[2], euler_torso_[2]);
}
void CEAC_3Dof::SendDataMqtt()
{   
    // // conventions for MQTT messages (modes):
    // // 1: CEAC
    // // -1: CECC
    // // -10: OFF
    // // 5: CCC
    // // 0: STAB

    // // Myoband EMG Data
    // for (int i = 0; i < 8; i++) {
    //     _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms_[i]));
    // }
    // _mqtt.publish("sam/emg_sum", std::to_string(emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2] + emgs_rms_[3] + emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6] + emgs_rms_[7]));
    // int emg_thresh_open, emg_thresh_close, emg_thresh_cocontr_short, emg_thresh_cocontr_hold;
    // // lawEMG_.getEMGThresholds(emg_thresh_open, emg_thresh_close, emg_thresh_cocontr_short, emg_thresh_cocontr_hold);
    // _mqtt.publish("sam/emg_thresh_open", std::to_string(emg_thresh_open)); // emg threshold for cocontraction
    // _mqtt.publish("sam/emg_thresh_close", std::to_string(emg_thresh_close));
    // _mqtt.publish("sam/emg_thresh_cocontr_short", std::to_string(emg_thresh_cocontr_short));
    // _mqtt.publish("sam/emg_thresh_cocontr_hold", std::to_string(emg_thresh_cocontr_hold));

    // // IMU Data
    // _mqtt.publish("sam/imu_trunk_roll", std::to_string(lawCEAC_.getTorsoRoll()));
    // _mqtt.publish("sam/imu_trunk_roll_initial", std::to_string(lawCEAC_.getTorsoInitialRoll()));
    // _mqtt.publish("sam/imu_trunk_roll_ref", std::to_string(lawCEAC_.getTorsoReferenceRoll()));
    // _mqtt.publish("sam/imu_trunk_pitch", std::to_string(lawCEAC_.getTorsoPitch()));
    // _mqtt.publish("sam/imu_trunk_pitch_ref", std::to_string(lawCEAC_.getTorsoReferencePitch()));
    // _mqtt.publish("sam/imu_trunk_yaw", std::to_string(lawCEAC_.getTorsoYaw()));
    // _mqtt.publish("sam/imu_trunk_yaw_ref", std::to_string(lawCEAC_.getTorsoReferenceYaw()));
    // _mqtt.publish("sam/imu_bno_roll", std::to_string(lawCEAC_.getHandRoll()));
    // _mqtt.publish("sam/imu_bno_roll_ref", std::to_string(lawCEAC_.getHandReferenceRoll()));
    // _mqtt.publish("sam/imu_bno_roll_ref_stab", std::to_string(lawCEAC_.getHandReferenceRollStab()));
    // _mqtt.publish("sam/imu_bno_pitch", std::to_string(lawCEAC_.getHandPitch()));
    // _mqtt.publish("sam/imu_bno_pitch_ref", std::to_string(lawCEAC_.getHandReferencePitch()));
    // _mqtt.publish("sam/imu_bno_yaw", std::to_string(lawCEAC_.getHandYaw()));
    // _mqtt.publish("sam/imu_bno_yaw_ref", std::to_string(lawCEAC_.getHandReferenceYaw()));

    // // Control Gains
    // _mqtt.publish("sam/gain_elbow_forward", std::to_string(lawCEAC_.getControlGainForwardBendElbow()));
    // _mqtt.publish("sam/gain_elbow_side", std::to_string(lawCEAC_.getControlGainSideBendElbow()));
    // _mqtt.publish("sam/gain_wrist_side", std::to_string(lawCEAC_.getControlGainSideBendWrist()));
    // _mqtt.publish("sam/gain_wrist", std::to_string(lawCEAC_.getControlGainWrist()));
    // _mqtt.publish("sam/gain_prono_stab", std::to_string(lawCEAC_.getPronoStabGain()));
    // _mqtt.publish("sam/gain_wrist_flex_side", std::to_string(lawCEAC_.getWristFlexSideGain()));
    // _mqtt.publish("sam/gain_wrist_flex_stab", std::to_string(lawCEAC_.getWristFlexStabGain()));

    // // Deadzones
    // _mqtt.publish("sam/deadzone_elbow", std::to_string(lawCEAC_.getDeadzoneElbow()));
    // _mqtt.publish("sam/deadzone_wrist", std::to_string(lawCEAC_.getDeadzoneWrist()));

    // // Cutoff Frequencies
    // _mqtt.publish("sam/cutoff_freq_elbow_forward", std::to_string(lawCEAC_.getCutoffFrequencyElbowForwardBend()));
    // _mqtt.publish("sam/cutoff_freq_elbow_side", std::to_string(lawCEAC_.getCutoffFrequencyElbowSideBend()));
    // _mqtt.publish("sam/cutoff_freq_wrist", std::to_string(lawCEAC_.getCutoffFrequencyWrist()));

    // // joint Outputs
    // _mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
    // _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));


    // switch (hand_action_) {
    // case HandAction::OPEN:
    //     _mqtt.publish("sam/hand_mode", std::to_string(1));
    //     break;
    // case HandAction::CLOSE:
    //     _mqtt.publish("sam/hand_mode", std::to_string(0));
    //     break;
    // }    
    // switch (elbow_mode_) {
    // case ElbowMode::CEAC:
    //     _mqtt.publish("sam/elbow_mode", std::to_string(5));
    //     break;
    // case ElbowMode::CCC:
    //     _mqtt.publish("sam/elbow_mode", std::to_string(1));
    //     break;
    // case ElbowMode::CECC:
    //     _mqtt.publish("sam/elbow_mode", std::to_string(-1));
    //     break;
    // }    
    // switch (wrist_mode_)
    // {
    // case WristMode::CEAC:
    //     _mqtt.publish("sam/wrist_mode", std::to_string(1));
    //     break;
    // case WristMode::STAB:
    //     _mqtt.publish("sam/wrist_mode", std::to_string(-1));
    //     break;
    // }
}
