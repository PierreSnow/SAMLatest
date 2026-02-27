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
    _menu->add_item("g6", "Set gain CEAC Shoulder humerus rotation induced", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setControlGainHumerusRotationShoulder(temp);});

    
    _menu->add_item("d1", "Set deadzone ELBOW forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForwardBendElbow(temp);});
    _menu->add_item("d2", "Set deadzone WRIST forearm", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForearmWrist(temp);});
    _menu->add_item("d3", "Set deadzone WRIST side bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneSideBendWrist(temp);});
    _menu->add_item("d4", "Set deadzone Shoulder torso", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneShoulderTorso(temp);});
    _menu->add_item("d5", "Set deadzone Shoulder humerus rotation", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneHumerusRotationShoulder(temp);});
    // _menu->add_item("d2", "Set deadzone ELBOW side bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneSideBendElbow(temp);});
    // _menu->add_item("d4", "Set deadzone WRIST forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setDeadzoneForwardBendWrist(temp);});

    _menu->add_item("f1", "Set cutoff frequency forward bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyForwardBend(temp);});
    _menu->add_item("f2", "Set cutoff frequency lateral bend", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyLateralBend(temp);});
    _menu->add_item("f3", "Set cutoff frequency forearm", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyForearm(temp);});
    _menu->add_item("f4", "Set cutoff frequency shoulder torso", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyShoulderTorso(temp);});
    _menu->add_item("f5", "Set cutoff frequency humerus rotation shoulder", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setCutoffFrequencyHumerusRotationShoulder(temp);});
    
    _menu->add_item("r", "Reset reference positions to current positions", [this](std::string){lawCEAC_.resetReferences();});
    _menu->add_item("ri", "Reset initial reference positions to current positions", [this](std::string){lawCEAC_.resetInitialReferences();});
    _menu->add_item("rh", "Reset humerus orientation", [this](std::string){reset_humerus_orientation();});
    _menu->add_item("rp", "Return to zero position", [this](std::string){ returning_to_zero_ = true; std::cout << "Returning to zero position..." << std::endl; });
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
    
    // INIT BNO (forearm)
    // robot_->sensors.bnoImu->initDevice();
    // robot_->sensors.bnoImu->tare();
    // robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_);
    // lawCEAC_.set_ForearmOrientation(euler_hand_[0], euler_hand_[1], euler_hand_[2]);
    
    // INIT NGIMU (torso)
    robot_->sensors.torso_ngimu->tare();
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);

    printf("Torso NGIMU tared.\n");

    
    // INIT NGIMU (humerus)
    robot_->sensors.humerus_ngimu->tare();
    robot_->sensors.humerus_ngimu->getEulerZYXZeroed(euler_humerus_);

    printf("Humerus NGIMU tared.\n");
    
    lawCEAC_.SetInitialTorsoOrientation(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    // lawCEAC_.SetInitialForearmOrientation(euler_ref_forearm_[0], euler_ref_forearm_[1], euler_ref_forearm_[2]);
    lawCEAC_.SetInitialHumerusOrientation(euler_humerus_[0], euler_humerus_[1], euler_humerus_[2]);
    // INIT ALL REFERENCES (forearm + torso)        
    startTime_ = clock::now();
    return true;
}

void CEAC_3Dof::cleanup()
{
    robot_->joints.wrist_pronation->setCurrent(0);
    robot_->joints.shoulder_rotation->setVelocity(0);
    robot_->joints.elbow_flexion->setVelocity(0);
    // robot_->user_feedback.leds->set(LedStrip::red, 11);
    std::cout << "CEAC 3Dof cleanup done. Program stopped." << std::endl;
}

void CEAC_3Dof::loop(double dt, clock::time_point time)
{
    //// BNO IMU on hand ////
    // robot_->sensors.bnoImu->getEulerZYXZeroed(euler_hand_); // actually not euler angles but Twist angles
    // lawCEAC_.set_ForearmOrientation(euler_hand_[0], euler_hand_[1], euler_hand_[2]);

    ///// NG IMU on torso /////
    robot_->sensors.torso_ngimu->get_euler(euler_torso_); 
    float euler_torso_temp[3];
    robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
    euler_torso_[2] = euler_torso_temp[2];
    lawCEAC_.set_TorsoOrientation(euler_torso_[0], euler_torso_[1], euler_torso_[2]);

    robot_->sensors.humerus_ngimu->getEulerZYXZeroed(euler_humerus_); 
    lawCEAC_.set_HumerusOrientation(euler_humerus_[0], euler_humerus_[1], euler_humerus_[2]);
    // printf("roll: %.1f, pitch: %.1f ,yaw: %.1f\n",euler_humerus_[0],euler_humerus_[1],euler_humerus_[2]);

    // emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();
    // lawEMG_.ComputeStates(emgs_rms_, hand_action_, wrist_mode_, elbow_mode_, Led_color_);


    // Update wrist positon for closed control loop for stab ///
    lawCEAC_.updateWristPosition(robot_->joints.wrist_pronation->getPosition()); 
    lawCEAC_.updateShoulderPosition(robot_->joints.shoulder_rotation->getPosition());
    // Call control law to get elbow and wirst velocities
    lawCEAC_.CEAC_control_Mode_3Dof(elbow_mode_, wrist_mode_, shoulder_vel_,elbow_vel_, wrist_vel_);    
    // set execution time for filters
    lawCEAC_.setExecTime(samplingPeriod);
    
    if (returning_to_zero_) {
        printf("Returning to zero... \n");
        return_to_zero_position();
    } else {
        robot_->joints.shoulder_rotation->setVelocitySafe(shoulder_vel_);
        robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_);
        // robot_->joints.wrist_pronation->setVelocity(wrist_vel_);

        // if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
        // if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
    }

    // Set LED color
    // robot_->user_feedback.leds->set(Led_color_, 11);
    // printf("Elbow velocity: %.0f (%.0f), Current in mAh: %.0f\n", robot_->joints.elbow_flexion->getVelocity(), elbow_vel_,robot_->joints.elbow_flexion->getCurrent());
    // printf("Hand roll: %.2f (ref: %.2f), Hand pitch: %.2f (ref: %.2f), Hand yaw: %.2f (ref: %.2f), Torso roll: %.2f (ref: %.2f)\n", euler_hand_[0], lawCEAC_.getRollForearmReference(), euler_hand_[1], lawCEAC_.getPitchForearmReference(), euler_hand_[2], lawCEAC_.getYawForearmReference(), euler_torso_[0], lawCEAC_.getRollTorsoReference());

    // printf("Hand yaw: %.2f, Torso yaw: %.2f \n", euler_hand_[2], euler_torso_[2]);
    CEAC_3Dof::SendDataMqtt();
}
void CEAC_3Dof::SendDataMqtt()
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
    _mqtt.publish("sam/shoulder_vel_encoder", std::to_string(robot_->joints.shoulder_rotation->getVelocity()));
    _mqtt.publish("sam/elbow_pos", std::to_string(robot_->joints.elbow_flexion->getPosition()));
    // _mqtt.publish("sam/wrist_pos", std::to_string(robot_->joints.wrist_pronation->getPosition()));
    _mqtt.publish("sam/shoulder_pos", std::to_string(robot_->joints.shoulder_rotation->getPosition()));
}
void CEAC_3Dof::reset_humerus_orientation()
{
    robot_->sensors.humerus_ngimu->tare();
}
void CEAC_3Dof::return_to_zero_position()
{
    double shoulder_pos = robot_->joints.shoulder_rotation->getPosition();
    double elbow_pos    = robot_->joints.elbow_flexion->getPosition();
    double wrist_pos    = robot_->joints.wrist_pronation->getPosition();

    double s_vel = 0.0, e_vel = 0.0, w_vel = 0.0;

    if      (shoulder_pos >  kReturnToZeroTol_) s_vel = -kReturnToZeroVel_;
    else if (shoulder_pos < -kReturnToZeroTol_) s_vel =  kReturnToZeroVel_;

    if      (elbow_pos >  kReturnToZeroTol_) e_vel = -kReturnToZeroVel_;
    else if (elbow_pos < -kReturnToZeroTol_) e_vel =  kReturnToZeroVel_;

    // if      (wrist_pos >  kReturnToZeroTol_) w_vel = -kReturnToZeroVel_;
    // else if (wrist_pos < -kReturnToZeroTol_) w_vel =  kReturnToZeroVel_;

    robot_->joints.shoulder_rotation->setVelocitySafe(s_vel);
    robot_->joints.elbow_flexion->setVelocitySafe(e_vel);
    // robot_->joints.wrist_pronation->setVelocity(w_vel);

    if (s_vel == 0.0 && e_vel == 0.0){ //&& w_vel == 0.0) {
        returning_to_zero_ = false;
        lawCEAC_.resetReferences();
        lawCEAC_.resetInitialReferences();
        reset_humerus_orientation();
        printf("Returning to zero complete.\n");
    }
}
