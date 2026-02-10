#include "Remote_3Dof.h"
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

Remote_3Dof::Remote_3Dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Remote_3Dof.cpp", samplingPeriod)
    , robot_(robot)
{

    // if (!check_ptr(robot_->sensors.bnoImu)) {
    //     throw std::runtime_error("Test BNO is missing components");
    // }
    _menu->set_code("Remote3");
    _menu->set_description("Remote control mode for FAST ARM 1.1 (1-Dof Wrist + elbow + shoulder)");

    int port = 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

}

Remote_3Dof::~Remote_3Dof()
{
    stop_and_join();
}
bool Remote_3Dof::setup()
{
    if (!robot_->joints.shoulder_rotation->isCalibrated())
    {
        robot_->joints.shoulder_rotation->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    }
    robot_->joints.shoulder_rotation->setEncoderZero(); //Manual calibration for shoulder necessary
    robot_->joints.elbow_flexion->setCalibrated(); // No calibration necessary for elbow
    if (!robot_->joints.elbow_flexion->isCalibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        while (!robot_->joints.elbow_flexion->isCalibrated()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    //robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;
    // INIT BNO (forearm)
    // robot_->sensors.bnoImu->initDevice();
    // robot_->sensors.bnoImu->tare();
    // robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_);
    // printf("BNO Euler angles (hand) zeroed: %f, %f, %f\n", euler_hand_[0], euler_hand_[1], euler_hand_[2]);

    // INIT NGIMU (torso)
    robot_->sensors.torso_ngimu->tare();
    robot_->sensors.torso_ngimu->get_euler(euler_ref_Remote_torso_);
    startTime_ = clock::now();
    return true;
}

void Remote_3Dof::cleanup()
{
    robot_->joints.wrist_pronation->setCurrent(0);
    robot_->joints.shoulder_rotation->setCurrent(0);
    robot_->joints.elbow_flexion->setVelocity(0);
    // robot_->user_feedback.leds->set(LedStrip::red, 11);
    std::cout << "Remote 3Dof cleanup done. Program stopped." << std::endl;
}

void Remote_3Dof::loop(double dt, clock::time_point time)
{
    //// BNO IMU on hand ////
    // robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_); // actually not euler angles but Twist angles

    ///// NG IMU on torso /////
    robot_->sensors.torso_ngimu->get_euler(euler_torso_); 
    float euler_torso_temp[3];
    robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
    euler_torso_[2] = euler_torso_temp[2];

     std::vector<std::byte> buf = socket_.receive();
    if (buf.size() != 6) return;                      // ignore anything else
    size_t elbow_extension = 1;
    size_t elbow_flexion = 0;
    size_t wrist_prono = 3;
    size_t wrist_supna = 2;
    size_t shoulder_left = 5;
    size_t shoulder_right = 4;

    printf("Received: ee:%d ef:%d wp:%d ws:%d sl:%d sr:%d\n",
        static_cast<int>(buf[elbow_extension]),
        static_cast<int>(buf[elbow_flexion]),
        static_cast<int>(buf[wrist_prono]),
        static_cast<int>(buf[wrist_supna]),
        static_cast<int>(buf[shoulder_left]),
        static_cast<int>(buf[shoulder_right]));

    double elbow_speed_=50;
    double wrist_speed_=50;
    double shoulder_speed_=50;

    if (static_cast<int>(buf[elbow_extension]) == 0) {
        elbow_vel_ = elbow_speed_;
        wrist_vel_ = 0;
        shoulder_vel_ = 0;
    }
    else if (static_cast<int>(buf[elbow_flexion]) == 0) {
        elbow_vel_ = -elbow_speed_;
        wrist_vel_ = 0;
        shoulder_vel_ = 0;
    }
    else if (static_cast<int>(buf[wrist_prono]) == 0) {
        wrist_vel_ = wrist_speed_;
        elbow_vel_ = 0;
        shoulder_vel_ = 0;
    }
    else if (static_cast<int>(buf[wrist_supna]) == 0) {
        wrist_vel_ = -wrist_speed_;
        elbow_vel_ = 0;
        shoulder_vel_ = 0;
    }
    else if (static_cast<int>(buf[shoulder_left]) == 0) {
        shoulder_vel_ = shoulder_speed_;
        elbow_vel_ = 0;
        wrist_vel_ = 0;
    }
    else if (static_cast<int>(buf[shoulder_right]) == 0) {
        shoulder_vel_ = -shoulder_speed_;
        elbow_vel_ = 0;
        wrist_vel_ = 0;
    }
    else{
        elbow_vel_ = 0;
        wrist_vel_ = 0;
        shoulder_vel_ = 0;
    }


    // emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();
    // lawEMG_.ComputeStates(emgs_rms_, hand_action_, wrist_mode_, elbow_mode_, Led_color_);
    
    robot_->joints.shoulder_rotation->setVelocitySafe(shoulder_vel_);
    robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_);
    robot_->joints.wrist_pronation->setVelocity(wrist_vel_);

    SendDataMqtt();
    // if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    // if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);

}
void Remote_3Dof::SendDataMqtt()
{   
    // // conventions for MQTT messages (modes):
    // // 1: Remote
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
    _mqtt.publish("sam/imu_trunk_roll", std::to_string(euler_torso_[0]));
    // _mqtt.publish("sam/imu_trunk_roll_initial", std::to_string(lawRemote_.getTorsoInitialRoll()));
    // _mqtt.publish("sam/imu_trunk_roll_ref", std::to_string(lawRemote_.getTorsoReferenceRoll()));
    _mqtt.publish("sam/imu_trunk_pitch", std::to_string(euler_torso_[1]));
    // _mqtt.publish("sam/imu_trunk_pitch_ref", std::to_string(lawRemote_.getTorsoReferencePitch()));
    _mqtt.publish("sam/imu_trunk_yaw", std::to_string(euler_torso_[2]));
    // _mqtt.publish("sam/imu_trunk_yaw_ref", std::to_string(lawRemote_.getTorsoReferenceYaw()));
    // _mqtt.publish("sam/imu_bno_roll", std::to_string(lawRemote_.getHandRoll()));
    // _mqtt.publish("sam/imu_bno_roll_ref", std::to_string(lawRemote_.getHandReferenceRoll()));
    // _mqtt.publish("sam/imu_bno_roll_ref_stab", std::to_string(lawRemote_.getHandReferenceRollStab()));
    // _mqtt.publish("sam/imu_bno_pitch", std::to_string(lawRemote_.getHandPitch()));
    // _mqtt.publish("sam/imu_bno_pitch_ref", std::to_string(lawRemote_.getHandReferencePitch()));
    // _mqtt.publish("sam/imu_bno_yaw", std::to_string(lawRemote_.getHandYaw()));
    // _mqtt.publish("sam/imu_bno_yaw_ref", std::to_string(lawRemote_.getHandReferenceYaw()));

    // // Control Gains
    // _mqtt.publish("sam/gain_elbow_forward", std::to_string(lawRemote_.getControlGainForwardBendElbow()));
    // _mqtt.publish("sam/gain_elbow_side", std::to_string(lawRemote_.getControlGainSideBendElbow()));
    // _mqtt.publish("sam/gain_wrist_side", std::to_string(lawRemote_.getControlGainSideBendWrist()));
    // _mqtt.publish("sam/gain_wrist", std::to_string(lawRemote_.getControlGainWrist()));
    // _mqtt.publish("sam/gain_prono_stab", std::to_string(lawRemote_.getPronoStabGain()));
    // _mqtt.publish("sam/gain_wrist_flex_side", std::to_string(lawRemote_.getWristFlexSideGain()));
    // _mqtt.publish("sam/gain_wrist_flex_stab", std::to_string(lawRemote_.getWristFlexStabGain()));

    // // Deadzones
    // _mqtt.publish("sam/deadzone_elbow", std::to_string(lawRemote_.getDeadzoneElbow()));
    // _mqtt.publish("sam/deadzone_wrist", std::to_string(lawRemote_.getDeadzoneWrist()));

    // // Cutoff Frequencies
    // _mqtt.publish("sam/cutoff_freq_elbow_forward", std::to_string(lawRemote_.getCutoffFrequencyElbowForwardBend()));
    // _mqtt.publish("sam/cutoff_freq_elbow_side", std::to_string(lawRemote_.getCutoffFrequencyElbowSideBend()));
    // _mqtt.publish("sam/cutoff_freq_wrist", std::to_string(lawRemote_.getCutoffFrequencyWrist()));

    // joint Outputs
    _mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
    // _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));
    _mqtt.publish("sam/shoulder_vel", std::to_string(shoulder_vel_));
    _mqtt.publish("sam/elbow_pos", std::to_string(robot_->joints.elbow_flexion->getPosition()));
    // _mqtt.publish("sam/wrist_pos", std::to_string(robot_->joints.wrist_pronation->getPosition()));
    _mqtt.publish("sam/shoulder_pos", std::to_string(robot_->joints.shoulder_rotation->getPosition()));


    // switch (hand_action_) {
    // case HandAction::OPEN:
    //     _mqtt.publish("sam/hand_mode", std::to_string(1));
    //     break;
    // case HandAction::CLOSE:
    //     _mqtt.publish("sam/hand_mode", std::to_string(0));
    //     break;
    // }    
    // switch (elbow_mode_) {
    // case ElbowMode::Remote:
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
    // case WristMode::Remote:
    //     _mqtt.publish("sam/wrist_mode", std::to_string(1));
    //     break;
    // case WristMode::STAB:
    //     _mqtt.publish("sam/wrist_mode", std::to_string(-1));
    //     break;
    // }
}
