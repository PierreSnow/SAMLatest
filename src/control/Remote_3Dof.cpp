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
    _menu->add_item("rh", "Reset humerus orientation", [this](std::string){reset_humerus_orientation();});
    _menu->add_item("rp", "Return to zero position", [this](std::string){ returning_to_zero_ = true; std::cout << "Returning to zero position..." << std::endl; });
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
    // if (!robot_->joints.shoulder_rotation->isCalibrated())
    // {
    //     robot_->joints.shoulder_rotation->calibrate();
    //     std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    // }
    // robot_->joints.shoulder_rotation->setEncoderZero(); //Manual calibration for shoulder necessary
    // // WARNING: robot_->joints.elbow_flexion->setCalibrated(); // No calibration necessary for elbow
    // if (!robot_->joints.elbow_flexion->isCalibrated())
    // {
    //     robot_->joints.elbow_flexion->calibrate();
    //     while (!robot_->joints.elbow_flexion->isCalibrated()) {
    //         std::this_thread::sleep_for(std::chrono::milliseconds(100));
    //     }
    // }
    // //robot_->sensors.torso_ngimu->cleanup();
    // std::cout << "Setup and calibration done" << std::endl;
    // // INIT BNO (forearm)
    // // robot_->sensors.bnoImu->initDevice();
    // // robot_->sensors.bnoImu->tare();
    // // robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_);
    // // printf("BNO Euler angles (hand) zeroed: %f, %f, %f\n", euler_hand_[0], euler_hand_[1], euler_hand_[2]);

    // // INIT NGIMU (torso)
    // robot_->sensors.torso_ngimu->tare();
    // robot_->sensors.torso_ngimu->get_euler(euler_ref_torso_);

    // // INIT NGIMU (humerus)
    // robot_->sensors.humerus_ngimu->tare();
    // robot_->sensors.humerus_ngimu->getEulerZYXZeroed(euler_ref_humerus_);


    // startTime_ = clock::now();
    // return true;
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
//     //// BNO IMU on hand ////
//     // robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_); // actually not euler angles but Twist angles

//     ///// NG IMU on torso /////
//     robot_->sensors.torso_ngimu->get_euler(euler_torso_); 
//     float euler_torso_temp[3];
//     robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
//     euler_torso_[2] = euler_torso_temp[2];

//     robot_->sensors.humerus_ngimu->getEulerZYXZeroed(euler_humerus_); 
//     float shoulder_pos_encoder = robot_->joints.shoulder_rotation->getPosition();
//     printf("Shoulder rotation: %.1f (humerus: %.1f, torso: %.1f, motor: %.1f)\n",euler_humerus_[2]-euler_torso_[2]+shoulder_pos_encoder,euler_humerus_[2],euler_torso_[2], shoulder_pos_encoder);
//     std::vector<std::byte> receivedBuf = socket_.receive();
//     if (receivedBuf.size() == 6) {
//         // Valid data received, update persistent buffer
//         buf = receivedBuf;
//         noDataCounter_ = 0;
//     } else {
//         // No valid data, keep using previous buf values
//         noDataCounter_++;
//         if (noDataCounter_ > 8) {
//             printf("WARNING: No valid data received for 5+ iterations. Resetting buffer to neutral position.\n");
//             buf = {std::byte(1), std::byte(1), std::byte(1), std::byte(1), std::byte(1), std::byte(1)};
//             noDataCounter_ = 0;
//         }
//     }
    
//     size_t elbow_extension = 3;
//     size_t elbow_flexion = 4;
//     size_t wrist_prono = 1;
//     size_t wrist_supna = 0;
//     size_t shoulder_left = 5;
//     size_t shoulder_right = 2;

//     // printf("Received: ee:%d ef:%d wp:%d ws:%d sl:%d sr:%d\n",
//     //     static_cast<int>(buf[elbow_extension]),
//     //     static_cast<int>(buf[elbow_flexion]),
//     //     static_cast<int>(buf[wrist_prono]),
//     //     static_cast<int>(buf[wrist_supna]),
//     //     static_cast<int>(buf[shoulder_left]),
//     //     static_cast<int>(buf[shoulder_right]));

//     double elbow_speed_=30;
//     double wrist_speed_=30;
//     double shoulder_speed_=30;

//     if (static_cast<int>(buf[elbow_extension]) == 0) {
//         elbow_vel_ = elbow_speed_;
//         wrist_vel_ = 0;
//         shoulder_vel_ = 0;
//     }
//     else if (static_cast<int>(buf[elbow_flexion]) == 0) {
//         elbow_vel_ = -elbow_speed_;
//         wrist_vel_ = 0;
//         shoulder_vel_ = 0;
//     }
//     else if (static_cast<int>(buf[wrist_prono]) == 0) {
//         wrist_vel_ = wrist_speed_;
//         elbow_vel_ = 0;
//         shoulder_vel_ = 0;
//     }
//     else if (static_cast<int>(buf[wrist_supna]) == 0) {
//         wrist_vel_ = -wrist_speed_;
//         elbow_vel_ = 0;
//         shoulder_vel_ = 0;
//     }
//     else if (static_cast<int>(buf[shoulder_left]) == 0) {
//         shoulder_vel_ = shoulder_speed_;
//         elbow_vel_ = 0;
//         wrist_vel_ = 0;
//     }
//     else if (static_cast<int>(buf[shoulder_right]) == 0) {
//         shoulder_vel_ = -shoulder_speed_;
//         elbow_vel_ = 0;
//         wrist_vel_ = 0;
//     }
//     else{
//         elbow_vel_ = 0;
//         wrist_vel_ = 0;
//         shoulder_vel_ = 0;
//     }


//     // emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();
//     // lawEMG_.ComputeStates(emgs_rms_, hand_action_, wrist_mode_, elbow_mode_, Led_color_);
    
//     if (returning_to_zero_) {
//         return_to_zero_position();
//         printf("Returning to zero... \n");
//     } else {
//         robot_->joints.shoulder_rotation->setVelocitySafe(shoulder_vel_);
//         robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_);
//         // robot_->joints.wrist_pronation->setVelocity(wrist_vel_);
//     }
//     SendDataMqtt();
//     // if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
//     // if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);

// }
// void Remote_3Dof::SendDataMqtt()
// {   
//     // // IMU Data
//     _mqtt.publish("sam/imu_trunk_roll", std::to_string(euler_torso_[0]));
//     _mqtt.publish("sam/imu_trunk_pitch", std::to_string(euler_torso_[1]));
//     _mqtt.publish("sam/imu_trunk_yaw", std::to_string(euler_torso_[2]));
//     _mqtt.publish("sam/imu_humerus_roll", std::to_string(euler_humerus_[0]));
//     _mqtt.publish("sam/imu_humerus_pitch", std::to_string(euler_humerus_[1]));
//     _mqtt.publish("sam/imu_humerus_yaw", std::to_string(euler_humerus_[2]));
   
//     // joint Outputs
//     _mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
//     _mqtt.publish("sam/elbow_vel_encoder", std::to_string(robot_->joints.elbow_flexion->getVelocity()));
//     // _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));
//     // _mqtt.publish("sam/wrist_vel_encoder", std::to_string(robot_->joints.wrist_pronation->getVelocity()));
//     _mqtt.publish("sam/shoulder_vel", std::to_string(shoulder_vel_));
//     _mqtt.publish("sam/shoulder_vel_encoder", std::to_string(robot_->joints.shoulder_rotation->getVelocity()));
//     _mqtt.publish("sam/elbow_pos", std::to_string(robot_->joints.elbow_flexion->getPosition()));
//     // _mqtt.publish("sam/wrist_pos", std::to_string(robot_->joints.wrist_pronation->getPosition()));
//     _mqtt.publish("sam/shoulder_pos", std::to_string(robot_->joints.shoulder_rotation->getPosition()));
}
void Remote_3Dof::reset_humerus_orientation()
{
    robot_->sensors.humerus_ngimu->tare();
}
void Remote_3Dof::return_to_zero_position()
{
    double shoulder_pos = robot_->joints.shoulder_rotation->getPosition();
    double elbow_pos    = robot_->joints.elbow_flexion->getPosition();

    double s_vel = 0.0, e_vel = 0.0;

    if      (shoulder_pos >  kReturnToZeroTol_) s_vel = -kReturnToZeroVel_;
    else if (shoulder_pos < -kReturnToZeroTol_) s_vel =  kReturnToZeroVel_;

    if      (elbow_pos >  kReturnToZeroTol_) e_vel = -kReturnToZeroVel_;
    else if (elbow_pos < -kReturnToZeroTol_) e_vel =  kReturnToZeroVel_;

    robot_->joints.shoulder_rotation->setVelocitySafe(s_vel);
    robot_->joints.elbow_flexion->setVelocitySafe(e_vel);

    if (s_vel == 0.0 && e_vel == 0.0) {
        returning_to_zero_ = false;
        reset_humerus_orientation();
        printf("Returning to zero complete.\n");
    }
}