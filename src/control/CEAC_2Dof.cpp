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

    // if (!check_ptr(robot_->sensors.bnoImu)) {
    //     throw std::runtime_error("Test BNO is missing components");
    // }
    _menu->set_code("CEAC2");
    _menu->set_description("CEAC control mode for FAST ARM 1.1 (1-Dof Wrist + elbow + shoulder)");
    _menu->add_item("pg", "Print gains.", [this](std::string) { lawCEAC_.printGains(); });

    _menu->add_item("g1", "Set gain CEAC ELBOW forward bend induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainForwardBendElbow(temp);});
    _menu->add_item("g2", "Set gain CEAC ELBOW side bend induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainSideBendElbow(temp);});
    _menu->add_item("g3", "Set gain CEAC WRIST side bend induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainSideBendWrist(temp);});
    _menu->add_item("g4", "Set gain CEAC WRIST forearm induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainForearmWrist(temp);});

    
    _menu->add_item("d1", "Set deadzone ELBOW forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForwardBendElbow(temp);});
    _menu->add_item("d2", "Set deadzone WRIST forearm", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForearmWrist(temp);});
    _menu->add_item("d3", "Set deadzone WRIST side bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneSideBendWrist(temp);});

    _menu->add_item("f1", "Set cutoff frequency forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyForwardBend(temp);});
    _menu->add_item("f2", "Set cutoff frequency lateral bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyLateralBend(temp);});
    _menu->add_item("f3", "Set cutoff frequency forearm", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyForearm(temp);});
    
    _menu->add_item("r", "Reset reference positions to current positions", [this](std::string){lawCEAC_.resetReferences();});
    _menu->add_item("ri", "Reset initial reference positions to current positions", [this](std::string){lawCEAC_.resetInitialReferences();});
    // _menu->add_item("rz", "Return to initial position", [this](std::string){return_to_initial_position();});

    _menu->add_item("e1", "Set EMG0 threshold", [this](std::string arg){emgThresholdClose_ = static_cast<uint16_t>(std::stoi(arg)); printf("EMG0 threshold (close) set to %u\n", emgThresholdClose_);});
    _menu->add_item("e2", "Set EMG1 threshold", [this](std::string arg){emgThresholdOpen_  = static_cast<uint16_t>(std::stoi(arg)); printf("EMG1 threshold (open) set to %u\n", emgThresholdOpen_);});
}

CEAC_2Dof::~CEAC_2Dof()
{
    stop_and_join();
}

bool CEAC_2Dof::setup()
{
    lawCEAC_.setSamplingTime(samplingPeriod);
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
    robot_->sensors.bnoImu->initDevice();
    robot_->sensors.bnoImu->tare();
    robot_->sensors.bnoImu->getEuler(euler_hand_);
    lawCEAC_.set_ForearmOrientation(euler_hand_[2], euler_hand_[1], euler_hand_[0]);
    
    // INIT NGIMU (torso)
    robot_->sensors.torso_ngimu->tare();
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);
    float euler_torso_temp[3];
    robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
    euler_torso_[2] = euler_torso_temp[2];
    
    lawCEAC_.SetInitialTorsoOrientation(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    lawCEAC_.SetInitialForearmOrientation(euler_hand_[2], euler_hand_[1], euler_hand_[0]);
    lawCEAC_.SetInitialHumerusOrientation(euler_humerus_[0], euler_humerus_[1], euler_humerus_[2]);
    // INIT ALL REFERENCES (forearm + torso)        

    

    startTime_ = clock::now();
    return true;
}

void CEAC_2Dof::cleanup()
{
    robot_->joints.wrist_pronation->setCurrent(0);
    robot_->joints.elbow_flexion->setVelocity(0);
    // robot_->user_feedback.leds->set(LedStrip::red, 11);
    std::cout << "CEAC 2Dof cleanup done. Program stopped." << std::endl;
}

void CEAC_2Dof::loop(double dt, clock::time_point time)
{
    //// BNO IMU on hand ////
    robot_->sensors.bnoImu->getEuler(euler_hand_); // actually not euler angles but Twist angles
    lawCEAC_.set_ForearmOrientation(euler_hand_[2], euler_hand_[1], euler_hand_[0]);

    ///// NG IMU on torso /////
    robot_->sensors.torso_ngimu->get_euler(euler_torso_); 
    float euler_torso_temp[3];
    robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
    euler_torso_[2] = euler_torso_temp[2];
    lawCEAC_.set_TorsoOrientation(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    // printf("Torso IMU - roll: %.1f, pitch: %.1f ,yaw: %.1f\n",euler_torso_[0],euler_torso_[1],euler_torso_[2]);

    lawCEAC_.set_HumerusOrientation(euler_humerus_[0], euler_humerus_[1], euler_humerus_[2]);
    // printf("roll: %.1f, pitch: %.1f ,yaw: %.1f\n",euler_humerus_[0],euler_humerus_[1],euler_humerus_[2]);



    // Update wrist positon for closed control loop for stab ///
    lawCEAC_.updateWristPosition(robot_->joints.wrist_pronation->getPosition()); 
    // lawCEAC_.updateShoulderPosition(robot_->joints.shoulder_rotation->getPosition());
    // Call control law to get elbow and wirst velocities
    lawCEAC_.CEAC_control_Mode_3Dof(elbow_mode_, wrist_mode_, shoulder_vel_,elbow_vel_, wrist_vel_);    
    // set execution time for filters
    lawCEAC_.setExecTime(samplingPeriod);
    
    // printf("elbow_vel: %.2f, wrist_vel: %.2f\n", elbow_vel_, wrist_vel_);

    // Read EMG0/EMG1 and drive hand similarly to Cybathlon logic:
    // highest active channel wins.
    robot_->sensors.readEmgChannels(emgRawValues_);
    uint16_t emg0_raw = emgRawValues_[0]; // ADC0 channel 0
    uint16_t emg1_raw = emgRawValues_[1]; // ADC0 channel 1

    // 4-tap FIR (same coefficients as legacy Cybathlon code)
    static const std::array<double, 4> emgFilterCoef = {0.1881, 0.3428, 0.3428, 0.1881};
    static uint16_t emgHist[2][4] = {{0}};

    for (int j = 3; j > 0; --j) {
        emgHist[0][j] = emgHist[0][j - 1];
        emgHist[1][j] = emgHist[1][j - 1];
    }
    emgHist[0][0] = emg0_raw;
    emgHist[1][0] = emg1_raw;

    double emg0_filt_d = 0.0;
    double emg1_filt_d = 0.0;
    for (int j = 0; j < 4; ++j) {
        emg0_filt_d += static_cast<double>(emgHist[0][j]) * emgFilterCoef[j];
        emg1_filt_d += static_cast<double>(emgHist[1][j]) * emgFilterCoef[j];
    }
    uint16_t emg0 = static_cast<uint16_t>(emg0_filt_d);
    uint16_t emg1 = static_cast<uint16_t>(emg1_filt_d);

    // printf("EMG0 raw/filt: %u/%u, EMG1 raw/filt: %u/%u\n", emg0_raw, emg0, emg1_raw, emg1);

    if (emg0 > emgThresholdClose_ && emg0 > emg1) {
        robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
    } else if (emg1 > emgThresholdOpen_ && emg1 > emg0) {
        robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    }
    else{
        robot_->joints.hand_rsl->makeContraction(RSLHand::STOP);
    }

    robot_->joints.elbow_flexion->setVelocitySafe(-elbow_vel_);
    robot_->joints.wrist_pronation->setVelocity(-wrist_vel_);

    // if (!go_to_zero_)
    // {
    //     robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_);
    //     robot_->joints.wrist_pronation->setVelocity(wrist_vel_);
    // }
    // else
    // {
    //     const double CONSTANT_VELOCITY = 50.0; // degrees per second
    //     const double TOLERANCE = 3.0; // degrees
        
    //     // Set velocity direction based on current position
    //     double elbow_vel_direction = (robot_->joints.elbow_flexion->getPosition() > TOLERANCE) ? -CONSTANT_VELOCITY : CONSTANT_VELOCITY;
    //     double wrist_vel_direction = (robot_->joints.wrist_pronation->getPosition() > TOLERANCE) ? -CONSTANT_VELOCITY : CONSTANT_VELOCITY;
        
    //     robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_direction);
    //     robot_->joints.wrist_pronation->setVelocity(wrist_vel_direction);
        
    //     if (std::abs(robot_->joints.elbow_flexion->getPosition()) < TOLERANCE && 
    //         std::abs(robot_->joints.wrist_pronation->getPosition()) < TOLERANCE)
    //         {
    //         go_to_zero_ = false;
    //     }
    // }

    if (hand_action_ == HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
    if (hand_action_ == HandAction::OPEN)  robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);

    // Set LED color
    // robot_->user_feedback.leds->set(Led_color_, 11);
    // printf("Elbow velocity: %.0f (%.0f), Current in mAh: %.0f\n", robot_->joints.elbow_flexion->getVelocity(), elbow_vel_,robot_->joints.elbow_flexion->getCurrent());
    // printf("Hand roll: %.2f (ref: %.2f), Hand pitch: %.2f (ref: %.2f), Hand yaw: %.2f (ref: %.2f), Torso roll: %.2f (ref: %.2f)\n", euler_hand_[0], lawCEAC_.getRollForearmReference(), euler_hand_[1], lawCEAC_.getPitchForearmReference(), euler_hand_[2], lawCEAC_.getYawForearmReference(), euler_torso_[0], lawCEAC_.getRollTorsoReference());

    // printf("Hand yaw: %.2f, Torso yaw: %.2f \n", euler_hand_[2], euler_torso_[2]);
    // CEAC_2Dof::SendDataMqtt();
}
void CEAC_2Dof::SendDataMqtt()
{   
    // // IMU Data
    _mqtt.publish("sam/imu_trunk_roll", std::to_string(euler_torso_[0]));
    _mqtt.publish("sam/imu_trunk_pitch", std::to_string(euler_torso_[1]));
    _mqtt.publish("sam/imu_trunk_yaw", std::to_string(euler_torso_[2]));
    _mqtt.publish("sam/imu_humerus_roll", std::to_string(euler_humerus_[0]));
    _mqtt.publish("sam/imu_humerus_pitch", std::to_string(euler_humerus_[1]));
    _mqtt.publish("sam/imu_humerus_yaw", std::to_string(euler_humerus_[2]));
   
    // joint Outputs
    _mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
    _mqtt.publish("sam/elbow_vel_encoder", std::to_string(robot_->joints.elbow_flexion->getVelocity()));
    // _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));
    // _mqtt.publish("sam/wrist_vel_encoder", std::to_string(robot_->joints.wrist_pronation->getVelocity()));
    _mqtt.publish("sam/shoulder_vel", std::to_string(shoulder_vel_));
    // _mqtt.publish("sam/shoulder_vel_encoder", std::to_string(robot_->joints.shoulder_rotation->getVelocity()));
    _mqtt.publish("sam/elbow_pos", std::to_string(robot_->joints.elbow_flexion->getPosition()));
    // _mqtt.publish("sam/wrist_pos", std::to_string(robot_->joints.wrist_pronation->getPosition()));
    // _mqtt.publish("sam/shoulder_pos", std::to_string(robot_->joints.shoulder_rotation->getPosition()));
}
// void CEAC_2Dof::return_to_initial_position()
// {
//     go_to_zero_ = true;
// }