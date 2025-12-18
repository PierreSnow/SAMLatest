#include "EMG_2Dof.h"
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

EMG_2Dof::EMG_2Dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("EMG_2Dof.cpp", samplingPeriod)
    , robot_(robot)
{
    // Initialize VIVE listener
    // checkVIVE_ = check_ptr(robot_->sensors.vive);
    // if(!checkVIVE_) throw std::runtime_error("VIVE Listener not working!");

    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }

    // if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl)) || robot_->joints.elbow_flexion->address() == 0x83) 
    // {
    //     throw std::runtime_error("EMG is missing components");
    // }
    int port = 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }
    _menu->set_code("EMG2");
    _menu->set_description("EMG control mode");
    _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); emg_handopen_threshold_=temp;});
    _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); emg_handclose_threshold_=temp;});
}

EMG_2Dof::~EMG_2Dof()
{
    stop_and_join();
    socket_.close();
}

bool EMG_2Dof::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    if (!robot_->joints.elbow_flexion->is_calibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    }
    //robot_->sensors.vive->begin(5005); 
    robot_->sensors.bnoImu->initDevice();
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    //robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;
    elbow_pos_=robot_->joints.elbow_flexion->pos();

    
    // --- Robust Initialization Loop (copied from EMG.cpp) ---
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 50;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        //robot_->sensors.vive->update();
        //VIVE_data_t current_data = robot_->sensors.vive->get_last_data();
        //lawCEAC_.setViveData(current_data);
        robot_->sensors.torso_ngimu->get_euler(euler_ref_EMG_torso_);
        lawCEAC_.setNG_IMUData(euler_ref_EMG_torso_[0], euler_ref_EMG_torso_[1], euler_ref_EMG_torso_[2]);
        initialized = lawCEAC_.InitReferencePositions(); // 0 for Ng IMU, 1 for VIVE
        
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
    // --- End Robust Initialization ---
    
    std::cout << "Reference positions initialized successfully" << std::endl;
    robot_->sensors.bnoImu->getEuler(euler_hand_);
    euler_ref_EMG_hand_[2] = euler_hand_[2];
    lawCEAC_.setElbowControlGain(3.0);
    lawCEAC_.setMaxElbowVel(35.0);
    startTime_ = clock::now();
    exec_time = samplingPeriod * 0.000001; 
    return true;
}

void EMG_2Dof::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void EMG_2Dof::loop(double dt, clock::time_point time)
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
    
    // Set elbow velocity
    //robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    // Set wrist velocity
    // if(wrist_vel_>=0) robot_->joints.wrist_pronation->forward(wrist_vel_);
    // else robot_->joints.wrist_pronation->backward(wrist_vel_);
    // Sey LEDs
    //robot_->user_feedback.leds->set(Led_color_, 11);



    // WRIST CONTROL
    robot_->sensors.bnoImu->getEuler(euler_hand_);

    emgs_rms_ = robot_-> sensors.myoband->get_emgs_rms();
    // emgs_rms_ = {0,0,0,0,0,0,0,0};
    int emg_sum = emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2] + emgs_rms_[3] + emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6] + emgs_rms_[7];
    int emg_threshold = 130;
    
    int emg_handopen =emgs_rms_[0] + emgs_rms_[1]+ emgs_rms_[2];

    int emg_handclose = emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6];

    above_threshold_counter_mode_ = std::max(0, above_threshold_counter_mode_);
    
    // Hand close gesture detection
    if (emg_handclose > emg_handclose_threshold_) {
        above_threshold_counter_handclose_++;
        // Prevent simultaneous hand gestures
        above_threshold_counter_handopen_ = std::max(0, above_threshold_counter_handopen_ - 1);
        // Execute hand close if threshold reached
        if (above_threshold_counter_handclose_ >= threshold_cycles_handclose_) {
            printf("Gesture <In> detected. Close rsl steeper hand.\n");
            robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
            hand_action_==HandAction::CLOSE;
            above_threshold_counter_handclose_ = 0;
        }
    } else {
        // Decay hand close counter more gradually
        above_threshold_counter_handclose_ -= 0.5;
    }
    
    // Hand open gesture detection
    if (emg_handopen > emg_handopen_threshold_) {
        above_threshold_counter_handopen_++;
        // Prevent simultaneous hand gestures
        above_threshold_counter_handclose_ = std::max(0, above_threshold_counter_handclose_ - 1);
        // Execute hand open if threshold reached
        if (above_threshold_counter_handopen_ >= threshold_cycles_handopen_) {
            printf("Gesture <Out> detected. Open rsl steeper hand.\n");
            robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
            hand_action_==HandAction::OPEN;
            above_threshold_counter_handopen_ = 0;
        }
    } else {
        // Decay hand open counter more gradually
        above_threshold_counter_handopen_ -= 0.5;
    }
    // Handle buttons:
    if (!socket_.available()) return;

    std::vector<std::byte> buf = socket_.receive();
    if (buf.size() != 6) return;                      // ignore anything else
    printf("Received: ");
    size_t elbow_extension = 1;
    size_t elbow_flexion = 0;
    size_t wrist_prono = 3;
    size_t wrist_supna = 2;

    if (static_cast<int>(buf[elbow_extension]) == 0) {
        std::cout << "Elbow extension" << std::endl;
        elbow_vel_ = elbow_gain_;
        wrist_vel_ = 0;
    }
    else if (static_cast<int>(buf[elbow_flexion]) == 0) {
        std::cout << "Elbow flexion" << std::endl;
        elbow_vel_ = -elbow_gain_;
        wrist_vel_ = 0;
    }
    else if (static_cast<int>(buf[wrist_prono]) == 0) {
        std::cout << "Wrist pronation" << std::endl;
        wrist_vel_ = wrist_gain_;
        elbow_vel_ = 0;
    }
    else if (static_cast<int>(buf[wrist_supna]) == 0) {
        std::cout << "Wrist supination" << std::endl;
        wrist_vel_ = -wrist_gain_;
        elbow_vel_ = 0;
    }
    else{
        std::cout << "No action" << std::endl;
        elbow_vel_ = 0;
        wrist_vel_ = 0;
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    robot_->joints.wrist_pronation->set_velocity_safe(wrist_vel_);

    if (elbow_pos_ <= robot_->joints.elbow_flexion->get_min_angle() || elbow_pos_ >= robot_->joints.elbow_flexion->get_max_angle()) elbow_vel_ = 0; // safety stop if limits reached
    elbow_pos_ += elbow_vel_ * samplingPeriod; // simple integration for elbow position estimation to avoid crashing roboclaw
    // every 100th loop, set the elbow position to avoid drift
    static int loop_counter = 0;
    loop_counter++;
    if (loop_counter >= 10) {
        loop_counter = 0;
        elbow_pos_ = robot_->joints.elbow_flexion->pos();
    }

    SendDataMqtt();

}

void EMG_2Dof::SendDataMqtt()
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
    //int emg_thresh_open, emg_thresh_close, emg_thresh_cocontr_short, emg_thresh_cocontr_hold;
    //lawEMG_.getEMGThresholds(emg_thresh_open, emg_thresh_close, emg_thresh_cocontr_short, emg_thresh_cocontr_hold);
    _mqtt.publish("sam/emg_thresh_open", std::to_string(emg_handopen_threshold_)); // emg threshold for cocontraction
    _mqtt.publish("sam/emg_thresh_close", std::to_string(emg_handclose_threshold_));
    //_mqtt.publish("sam/emg_thresh_cocontr_short", std::to_string(emg_thresh_cocontr_short));
    //_mqtt.publish("sam/emg_thresh_cocontr_hold", std::to_string(emg_thresh_cocontr_hold));

    // IMU Data
    _mqtt.publish("sam/imu_trunk_roll", std::to_string(lawCEAC_.getTorsoRoll()));
    _mqtt.publish("sam/imu_trunk_roll_initial", std::to_string(lawCEAC_.getTorsoInitialRoll()));
    //_mqtt.publish("sam/imu_trunk_roll_ref", std::to_string(lawCEAC_.getTorsoReferenceRoll()));
    _mqtt.publish("sam/imu_trunk_pitch", std::to_string(lawCEAC_.getTorsoPitch()));
    //_mqtt.publish("sam/imu_trunk_pitch_ref", std::to_string(lawCEAC_.getTorsoReferencePitch()));
    _mqtt.publish("sam/imu_trunk_yaw", std::to_string(lawCEAC_.getTorsoYaw()));
    //_mqtt.publish("sam/imu_trunk_yaw_ref", std::to_string(lawCEAC_.getTorsoReferenceYaw()));
    _mqtt.publish("sam/imu_bno_roll", std::to_string(lawCEAC_.getHandRoll()));
    //_mqtt.publish("sam/imu_bno_roll_ref", std::to_string(lawCEAC_.getHandReferenceRoll()));
    //_mqtt.publish("sam/imu_bno_roll_ref_stab", std::to_string(lawCEAC_.getHandReferenceRollStab()));
    _mqtt.publish("sam/imu_bno_pitch", std::to_string(lawCEAC_.getHandPitch()));
    //_mqtt.publish("sam/imu_bno_pitch_ref", std::to_string(lawCEAC_.getHandReferencePitch()));
    _mqtt.publish("sam/imu_bno_yaw", std::to_string(lawCEAC_.getHandYaw()));
    //_mqtt.publish("sam/imu_bno_yaw_ref", std::to_string(lawCEAC_.getHandReferenceYaw()));

    // Control Gains
    //_mqtt.publish("sam/gain_elbow_forward", std::to_string(lawCEAC_.getControlGainForwardBendElbow()));
    //_mqtt.publish("sam/gain_elbow_side", std::to_string(lawCEAC_.getControlGainSideBendElbow()));
    //_mqtt.publish("sam/gain_wrist_side", std::to_string(lawCEAC_.getControlGainSideBendWrist()));
    //_mqtt.publish("sam/gain_wrist", std::to_string(lawCEAC_.getControlGainWrist()));
    //_mqtt.publish("sam/gain_prono_stab", std::to_string(lawCEAC_.getPronoStabGain()));
    //_mqtt.publish("sam/gain_wrist_flex_side", std::to_string(lawCEAC_.getWristFlexSideGain()));
    //_mqtt.publish("sam/gain_wrist_flex_stab", std::to_string(lawCEAC_.getWristFlexStabGain()));

    // Deadzones
    //_mqtt.publish("sam/deadzone_elbow", std::to_string(lawCEAC_.getDeadzoneElbow()));
    //_mqtt.publish("sam/deadzone_wrist", std::to_string(lawCEAC_.getDeadzoneWrist()));

    // Cutoff Frequencies
    //_mqtt.publish("sam/cutoff_freq_elbow_forward", std::to_string(lawCEAC_.getCutoffFrequencyElbowForwardBend()));
    //_mqtt.publish("sam/cutoff_freq_elbow_side", std::to_string(lawCEAC_.getCutoffFrequencyElbowSideBend()));
    //_mqtt.publish("sam/cutoff_freq_wrist", std::to_string(lawCEAC_.getCutoffFrequencyWrist()));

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
    //switch (elbow_mode_) {
    //case ElbowMode::CEAC:
    //    _mqtt.publish("sam/elbow_mode", std::to_string(5));
    //    break;
    //case ElbowMode::CCC:
    //    _mqtt.publish("sam/elbow_mode", std::to_string(1));
    //    break;
    //case ElbowMode::CECC:
    //    _mqtt.publish("sam/elbow_mode", std::to_string(-1));
    //    break;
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
