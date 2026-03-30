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

    _menu->add_item("g1", "Set gain CEAC ELBOW forward bend induced", [this](std::string arg){
        double temp = std::stod(arg);
        lawCEAC_.setControlGainForwardBendElbow(temp);
        nominalElbowForwardGain_ = temp;
        lawEMG2_.parametersMutable().nominalElbowForwardGain = temp;
    });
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

    _menu->add_item("e1", "Set emg_bizeps threshold for CLOSE", [this](std::string arg){
        const auto value = static_cast<uint16_t>(std::stoi(arg));
        lawEMG2_.parametersMutable().emgThresholdClose = value;
        printf("emg_bizeps threshold (close) set to %u\n", value);
    });
    _menu->add_item("e2", "Set emg_triceps threshold for OPEN", [this](std::string arg){
        const auto value = static_cast<uint16_t>(std::stoi(arg));
        lawEMG2_.parametersMutable().emgThresholdOpen = value;
        printf("emg_triceps threshold (open) set to %u\n", value);
    });
    int port = 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }
}

CEAC_2Dof::~CEAC_2Dof()
{
    stop_and_join();
}

bool CEAC_2Dof::setup()
{
    lawCEAC_.setSamplingTime(samplingPeriod);
    nominalElbowForwardGain_ = lawCEAC_.getControlGainForwardBendElbow();

    auto &emgParams = lawEMG2_.parametersMutable();
    emgParams.nominalElbowForwardGain = nominalElbowForwardGain_;
    emgParams.boostElbowForwardGain = 10.0;
    emgParams.boostOpenSpeed = 9;
    emgParams.boostActivationDelaySec = 2.0;
    emgParams.boostDurationSec = 3.0;
    emgParams.boostRetriggerCooldownSec = 2.0;
    emgParams.doubleBicepsHighThreshold = 3600;
    emgParams.doubleBicepsReleaseThreshold = 1500;
    emgParams.contractMinSec = 0.06;
    emgParams.contractMaxSec = 0.45;
    emgParams.releaseMinSec = 0.04;
    emgParams.releaseMaxSec = 0.50;
    emgParams.filterOutsideBoost = true;
    emgParams.detectDoubleOnFilteredSignal = false;

    lawEMG2_.resetState();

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
    // printf("roll: %.1f, pitch: %.1f ,yaw: %.1f\n",euler_humerus_[0],euler_humerus_[1],euler_humerus_[2]);

    // Read EMGs and delegate all EMG interpretation to lawEMG2.
    robot_->sensors.readEmgChannels(emgRawValues_);
    //simulateEMG_Remote(emgRawValues_); // Simulate EMG values based on button presses on the remote, for testing without electrodes

    LawEMG2::Output emgOut;
    // Use configured loop period to keep gesture timing deterministic.
    lawEMG2_.process(emgRawValues_[1], emgRawValues_[0], samplingPeriod, emgOut);
    boostPending_ = emgOut.boostPending;
    boostActive_ = emgOut.boostActive;

    updateBoostBeepSequence(samplingPeriod, emgOut.triggerBoostPendingBeep, emgOut.triggerBoostStartBeep);

    lawCEAC_.setControlGainForwardBendElbow(emgOut.elbowForwardGain);

    // if (emgOut.handCommand == LawEMG2::HandCommand::OPEN) {
    //     robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 9); //emgOut.handSpeed
    // } else if (emgOut.handCommand == LawEMG2::HandCommand::CLOSE) {
    //     robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 9);
    // } else {
    //     robot_->joints.hand_rsl->makeContraction(RSLHand::STOP);
    // }

    if ((emgRawValues_[1] >3000) && (emgRawValues_[1] >emgRawValues_[0])) {
        robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 9); //emgOut.handSpeed
    } else if ((emgRawValues_[0] >3000) && (emgRawValues_[0] >emgRawValues_[1])) {
        robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 9);
    } else {
        robot_->joints.hand_rsl->makeContraction(RSLHand::STOP);
    }

    // Update wrist positon for closed control loop for stab ///
    lawCEAC_.updateWristPosition(robot_->joints.wrist_pronation->getPos());
    // lawCEAC_.updateShoulderPosition(robot_->joints.shoulder_rotation->getPos());
    // Call control law to get elbow and wrist velocities
    lawCEAC_.CEAC_control_Mode_3Dof(elbow_mode_, wrist_mode_, shoulder_vel_, elbow_vel_, wrist_vel_);
    // set execution time for filters
    lawCEAC_.setExecTime(samplingPeriod);

    robot_->joints.elbow_flexion->setVelSafe(-elbow_vel_);
    if (!emgOut.boostActive) robot_->joints.wrist_pronation->setVelocity(-wrist_vel_);
    else robot_->joints.wrist_pronation->setVelocity(0);

    printQuaternionsAndAnatomicalAngles();
    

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
    //     double elbow_vel_direction = (robot_->joints.elbow_flexion->getPos() > TOLERANCE) ? -CONSTANT_VELOCITY : CONSTANT_VELOCITY;
    //     double wrist_vel_direction = (robot_->joints.wrist_pronation->getPos() > TOLERANCE) ? -CONSTANT_VELOCITY : CONSTANT_VELOCITY;
        
    //     robot_->joints.elbow_flexion->setVelocitySafe(elbow_vel_direction);
    //     robot_->joints.wrist_pronation->setVelocity(wrist_vel_direction);
        
    //     if (std::abs(robot_->joints.elbow_flexion->getPos()) < TOLERANCE && 
    //         std::abs(robot_->joints.wrist_pronation->getPos()) < TOLERANCE)
    //         {
    //         go_to_zero_ = false;
    //     }
    // }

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
    _mqtt.publish("sam/elbow_vel_encoder", std::to_string(robot_->joints.elbow_flexion->getVel()));
    // _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));
    // _mqtt.publish("sam/wrist_vel_encoder", std::to_string(robot_->joints.wrist_pronation->getVelocity()));
    _mqtt.publish("sam/shoulder_vel", std::to_string(shoulder_vel_));
    // _mqtt.publish("sam/shoulder_vel_encoder", std::to_string(robot_->joints.shoulder_rotation->getVelocity()));
    _mqtt.publish("sam/elbow_pos", std::to_string(robot_->joints.elbow_flexion->getPos()));
    // _mqtt.publish("sam/wrist_pos", std::to_string(robot_->joints.wrist_pronation->getPos()));
    // _mqtt.publish("sam/shoulder_pos", std::to_string(robot_->joints.shoulder_rotation->getPos()));
}
// void CEAC_2Dof::return_to_initial_position()
// {
//     go_to_zero_ = true;
// }
void CEAC_2Dof::simulateEMG_Remote(uint16_t* values) //(std::string arg)
{
    std::vector<std::byte> receivedBuf = socket_.receive();
    if (receivedBuf.size() == 6) {
        // Valid data received, update persistent buffer
        buf = receivedBuf;
        noDataCounter_ = 0;
    } else {
        // No valid data, keep using previous buf values
        noDataCounter_++;
        if (noDataCounter_ > 8) {
            printf("WARNING: No valid data received for 5+ iterations. Resetting buffer to neutral position.\n");
            buf = {std::byte(1), std::byte(1), std::byte(1), std::byte(1), std::byte(1), std::byte(1)};
            noDataCounter_ = 0;
        }
    }
    if (static_cast<int>(buf[0]) == 0) {
        values[0] = 0; // biceps
        values[1] = 4000; // triceps
    }
    else if (static_cast<int>(buf[1]) == 0) {
        values[0] = 4000; // biceps
        values[1] = 0;    // triceps
    }
    else 
    {
        values[0] = 0; // biceps
        values[1] = 0; // triceps
    }
}

void CEAC_2Dof::updateBoostBeepSequence(double dt, bool startAnnouncement, bool boostStarted)
{
    if (startAnnouncement) {
        // Immediate user feedback when the double contraction is detected.
        //robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ, boostBeepToneHz_);
        boostShortBeepsRemaining_ = boostShortBeepsCount_;
        boostBeepState_ = BoostBeepState::WAIT_NEXT_SHORT_BEEP;
        boostBeepTimerSec_ = boostBeepPauseSec_;
    }

    if (boostStarted) {
        robot_->user_feedback.buzzer->makeNoise(Buzzer::LONG_BUZZ, boostActivationLongBeepFreqHz_);
        boostBeepState_ = BoostBeepState::IDLE;
        boostBeepTimerSec_ = 0.0;
        return;
    }

    if (boostBeepState_ == BoostBeepState::IDLE) {
        return;
    }

    boostBeepTimerSec_ = std::max(0.0, boostBeepTimerSec_ - dt);
    if (boostBeepTimerSec_ > 0.0) {
        return;
    }

    switch (boostBeepState_) {
    case BoostBeepState::WAIT_NEXT_SHORT_BEEP:
        if (boostShortBeepsRemaining_ > 0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ, boostBeepToneHz_);
            --boostShortBeepsRemaining_;
            boostBeepTimerSec_ = boostBeepPauseSec_;
        }

        if (boostShortBeepsRemaining_ <= 0) {
            boostBeepState_ = BoostBeepState::WAIT_BOOST_START;
            boostBeepTimerSec_ = 0.0;
        }
        break;

    case BoostBeepState::WAIT_BOOST_START:
        // Keep waiting for boostStarted event from lawEMG2.
        break;

    case BoostBeepState::IDLE:
    default:
        break;
    }
}

void CEAC_2Dof::printQuaternionsAndAnatomicalAngles()
{
    const auto &emgParams = lawEMG2_.parameters();

    const double trunkRoll = euler_torso_[0];
    const double trunkPitch = euler_torso_[1];
    const double trunkRollRef = lawCEAC_.getRollTorsoReference();
    const double trunkPitchRef = lawCEAC_.getPitchTorsoReference();

    const bool bicepsContracted = (emgRawValues_[0] > emgParams.emgThresholdClose);
    const bool tricepsContracted = (emgRawValues_[1] > emgParams.emgThresholdOpen);

    const double elbowMeasuredVel = robot_->joints.elbow_flexion->getVel();
    const double elbowCmdVel = -elbow_vel_;
    const double wristMeasuredVel = robot_->joints.wrist_pronation->getVel();
    const double wristCmdVel = boostActive_ ? 0.0 : -wrist_vel_;

    const char *boostState = "IDLE";
    if (boostActive_) {
        boostState = "BOOST";
    } else if (boostPending_) {
        boostState = "ARMING BOOST";
    }

    printf("\033[2J\033[H");
    printf("============================================================\n");
    printf("CEAC Control - Active Variables (50Hz)\n");
    printf("============================================================\n\n");

    printf("Boost state      : %s\n", boostState);
    printf("Biceps           : %s (%5u)\n", bicepsContracted ? "CONTRACTED" : "relaxed", emgRawValues_[1]);
    printf("Triceps          : %s (%5u)\n\n", tricepsContracted ? "CONTRACTED" : "relaxed", emgRawValues_[0]);

    printf("Trunk roll [deg] : %7.2f (ref: %7.2f)\n", trunkRoll, trunkRollRef);
    printf("Trunk pitch[deg] : %7.2f (ref: %7.2f)\n\n", trunkPitch, trunkPitchRef);

    printf("Elbow gain       : %7.3f\n", lawCEAC_.getControlGainForwardBendElbow());
    printf("Wrist gain       : %7.3f\n", lawCEAC_.getControlGainSideBendWrist());
    printf("Elbow deadzone   : %7.3f\n", lawCEAC_.getDeadzoneForwardBendElbow());
    printf("Wrist deadzone   : %7.3f\n", lawCEAC_.getDeadzoneSideBendWrist());
    printf("Elbow cutoff [Hz]: %7.3f\n", lawCEAC_.getCutoffFrequencyForwardBend());
    printf("Wrist cutoff [Hz]: %7.3f\n\n", lawCEAC_.getCutoffFrequencyLateralBend());

    printf("Elbow vel [deg/s]: %7.2f (cmd: %7.2f)\n", elbowMeasuredVel, elbowCmdVel);
    printf("Wrist vel [deg/s]: %7.2f (cmd: %7.2f)\n", wristMeasuredVel, wristCmdVel);

    if(abs(elbowCmdVel)) printf("RECONFIGURATION MODE ATIVE!!!!\n");
}
