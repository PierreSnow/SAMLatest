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
    _menu->add_item("emaskop", "measure emg for new open mask", [this](std::string){setEmgMaskOpen();});
    _menu->add_item("emaskcl", "measure emg for new close mask", [this](std::string){setEmgMaskClose();});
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
        initialized = lawCEAC_.InitReferencePositions(0); // 0 for Ng IMU, 1 for VIVE
        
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

    ///// NG IMU on torso ////
    robot_->sensors.torso_ngimu->getXYZanglesZeroed(euler_torso_); // actually not euler angles but Twist angles
    lawCEAC_.setNG_IMUData(euler_torso_[1], euler_torso_[0], euler_torso_[2]);

    //lawEMG_.ComputeStates(robot_->sensors.myoband->get_emgs_rms(), MaskOpen_, MaskClose_, wrist_mode_, elbow_mode_, hand_action_);

    switch (controlMode_) {
        case 1:
            lawCEAC_.CEAC_control_Mode1(elbow_mode_, wrist_mode_, elbow_vel_, wrist_vel_, Led_color_); //2 Dof Jacobian mode
            break;
        case 2:
            lawCEAC_.CEAC_control_Mode2(elbow_mode_, wrist_mode_, elbow_vel_, wrist_vel_, flex_vel_, Led_color_); //3 Dof Jacobian mode
            break;
    }
    lawCEAC_.setExecTime(std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count());
    
    // Set elbow velocity (only do closed loop if necessary since elbow is not backdrivable)
    (std::abs(elbow_vel_) > 0) ? robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_) : robot_->joints.elbow_flexion->forward(0);
    // Set wrist velocity with saturation at 127
    (wrist_vel_ >= 0) ? robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_)) : robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
    if (controlMode_==2) (flex_vel_>=0) ? robot_->joints.wrist_flexion->forward(std::min(127.0,flex_vel_)) : robot_->joints.wrist_flexion->backward(std::min(127.0,-flex_vel_));

    // Set LED color
    robot_->user_feedback.leds->set(Led_color_, 11);

    //printf("Trunk bend: %.2f, Trunk ref: %.2f, elbow_vel: %.2f\n",lawVive_.getRoll(),lawVive_.getRollReference(),elbow_vel_);

    //// WENDELINS EMG STUFF ////
    try {
        emgs_rms = robot_->sensors.myoband->get_emgs_rms();
    } catch (const std::exception& e) {
        std::cerr << "Error getting EMG RMS data: " << e.what() << std::endl;
        // Set default values or handle the error appropriately
        emgs_rms.assign(8, 0);
    }
    //emgs_rms.assign(8, 0);
    int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
    int emg_threshold = 130;
    
    int emg_handopen =emgs_rms[0] + emgs_rms[1]+ emgs_rms[2];

    int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6];

    // printf("EMG values: [0: %d, 1: %d, 2: %d, 3: %d, 4: %d, 5: %d, 6: %d, 7: %d], Hand open: %d, Hand close: %d\n", 
    //        emgs_rms[0], emgs_rms[1], emgs_rms[2], emgs_rms[3], 
    //        emgs_rms[4], emgs_rms[5], emgs_rms[6], emgs_rms[7], 
    //        emg_handopen, emg_handclose);

    above_threshold_counter_mode_ = std::max(0, above_threshold_counter_mode_);

    // Mode switching logic based on overall EMG activity
    if (emg_sum > emg_threshold) {
        // EMG activity detected - increment mode switching counter
        above_threshold_counter_mode_++;
        // Decay hand gesture counters when in mode switching state
        above_threshold_counter_handclose_ = std::max(0, above_threshold_counter_handclose_ - 1);
        above_threshold_counter_handopen_ = std::max(0, above_threshold_counter_handopen_ - 1);
        
        // Check if we've exceeded the threshold to switch modes
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_) {
            // Determine which mode we're switching to
            bool switching_to_stab = (mode_ == Mode_CEAC);
            mode_ = switching_to_stab ? Mode_stab : Mode_CEAC;
            
            // Provide user feedback
            printf("Switched to %s Mode\n\n", switching_to_stab ? "Stabilization" : "CEAC");
            robot_->user_feedback.buzzer->makeNoise(switching_to_stab ? Buzzer::STANDARD_BUZZ : Buzzer::DOUBLE_BUZZ);
            // Re-initialize IMU after mode switch
            //robot_->sensors.bnoImu->initDevice();

            //std::this_thread::sleep_for(std::chrono::milliseconds(100));
            
            // Mode-specific initialization
            if (switching_to_stab) {
                // Reset wrist encoder position for stabilization mode
                robot_->joints.wrist_pronation->set_encoder_position(0);
                lawCEAC_.set_roll_forearm_reference_stab_(euler_hand_[0]);
                lawCEAC_.set_yaw_forearm_ref_stab_(euler_hand_[2]);
            } else {
                // Set reference orientation for CEAC mode
                euler_ref_CEAC_hand_[0] = euler_hand_[0];
                euler_ref_CEAC_hand_[1] = euler_hand_[1];
                euler_ref_CEAC_hand_[2] = euler_hand_[2];
                robot_->joints.wrist_flexion->forward(0);
                robot_->joints.wrist_pronation->forward(0);
            }
            above_threshold_counter_mode_ = 0;
        }
    } else {
        // No significant EMG activity - decay mode switching counter
        above_threshold_counter_mode_ = std::max(0, above_threshold_counter_mode_ - 1);
        
        // Hand close gesture detection
        if (emg_handclose > emg_handclose_threshold) {
            above_threshold_counter_handclose_++;
            // Prevent simultaneous hand gestures
            above_threshold_counter_handopen_ = std::max(0, above_threshold_counter_handopen_ - 1);
            
            // Execute hand close if threshold reached
            if (above_threshold_counter_handclose_ >= threshold_cycles_handclose_) {
                printf("Gesture <In> detected. Close rsl steeper hand.\n");
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
                above_threshold_counter_handclose_ = 0;
            }
        } else {
            // Decay hand close counter more gradually
            above_threshold_counter_handclose_ -= 0.5;
        }
        
        // Hand open gesture detection
        if (emg_handopen > emg_handopen_threshold) {
            above_threshold_counter_handopen_++;
            // Prevent simultaneous hand gestures
            above_threshold_counter_handclose_ = std::max(0, above_threshold_counter_handclose_ - 1);
            
            // Execute hand open if threshold reached
            if (above_threshold_counter_handopen_ >= threshold_cycles_handopen_) {
                printf("Gesture <Out> detected. Open rsl steeper hand.\n");
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
                above_threshold_counter_handopen_ = 0;
            }
        } else {
            // Decay hand open counter more gradually
            above_threshold_counter_handopen_ -= 0.5;
        }
    }
        
    // Wrist control based on current mode
    wrist_rot_ = robot_->joints.wrist_pronation->pos();
    lawCEAC_.setWristRotation(wrist_rot_);
    wrist_flex_ = robot_->joints.wrist_flexion->pos();
    lawCEAC_.setWristFlexion(wrist_flex_);
    switch (mode_) {
        case Mode_CEAC:
            stab_ = 0;
            break;
            
        case Mode_stab:
            stab_ = 1;
            break;
    }

    // lightshow
    if (robot_->user_feedback.leds) {
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_mode_/threshold_cycles_mode_);} //10);}
        else if (mode_ == Mode_CEAC) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
        else if (mode_ == Mode_stab) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
    }



    // Set LEDs
    //robot_->user_feedback.leds->set(Led_color_, 11);
    SendDataMqtt();
    startTime_ = clock::now();
}

void CEAC_3Dof::LowPassFilter(double cutoffFrequency, auto input, auto& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = samplingPeriod / (tau + samplingPeriod);
    output = alpha * input + (1.0 - alpha) * output;
}

void CEAC_3Dof::SendDataMqtt()
{   
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms[i]));
    }
}

void CEAC_3Dof::setEmgMaskOpen()
{
    std::array<std::array<uint8_t, 8>, 10> emgs_open_history;
    std::vector<int32_t> emgs_sum = {0,0,0,0,0,0,0,0};

    std::cout << "Recording EMG values for OPEN gesture in ..." << std::endl << "3" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "2" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "1" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "Measureing EMGs for OPEN gesture." << std::endl;
    
    for (int i = 0; i < 10; ++i) {
        emgs_rms_ = robot_-> sensors.myoband->get_emgs_rms();
        std::transform(emgs_sum.begin(), emgs_sum.end(), emgs_rms_.begin(), emgs_sum.begin(), std::plus<>());
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // create index vector [0,1,2,3,4,5,6,7], sort based on emgs_sum
    std::vector<int8_t> indices(8);
    std::iota(indices.begin(), indices.end(), 0);

    // Partially sort indices based on values in v (top 3 descending)
    std::partial_sort(
        indices.begin(),
        indices.begin() + 3,
        indices.end(),
        [&](size_t a, size_t b) { return emgs_sum[a] > emgs_sum[b]; }
    );

    // Build result vector
    std::vector<int8_t> temp_MaskOpen(emgs_sum.size(), 0);
    for (int i = 0; i < 3; i++) {
        temp_MaskOpen[indices[i]] = 1;
    }

    // print temp_MaskOpen and if yes -> adopt for MaskOpen_
    printf("MaskOpen adopted:     ");
    for (auto x : temp_MaskOpen) std::cout << static_cast<int>(x) << " ";
    std::cout << "\n";

    MaskOpen_ = temp_MaskOpen;
}

/////////////////////////////

void CEAC_3Dof::setEmgMaskClose()
{
    std::array<std::array<uint8_t, 8>, 10> emgs_close_history;
    std::vector<int32_t> emgs_sum = {0,0,0,0,0,0,0,0};

    std::cout << "Recording EMG values for CLOSE gesture in ..." << std::endl << "3" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "2" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "1" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "Measureing EMGs for CLOSE gesture." << std::endl;
    
    for (int i = 0; i < 10; ++i) {
        std::cout << i << std::endl;
        emgs_rms_ = robot_-> sensors.myoband->get_emgs_rms();
        std::cout << i << std::endl;
        std::transform(emgs_sum.begin(), emgs_sum.end(), emgs_rms_.begin(), emgs_sum.begin(), std::plus<>());
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

    }
    
    // create index vector [0,1,2,3,4,5,6,7], sort based on emgs_sum
    std::vector<int8_t> indices = {0,0,0,0,0,0,0,0};
    std::iota(indices.begin(), indices.end(), 0);

    // Partially sort indices based on values in v (top 3 descending)
    std::partial_sort(
        indices.begin(),
        indices.begin() + 3,
        indices.end(),
        [&](size_t a, size_t b) { return emgs_sum[a] > emgs_sum[b]; }
    );

    // Build result vector
    std::vector<int8_t> temp_MaskClose(emgs_sum.size(), 0);
    for (int i = 0; i < 3; i++) {
        temp_MaskClose[indices[i]] = 1;
    }

    // print temp_MaskOpen and if yes -> adopt for MaskOpen_
    printf("MaskClose adopted:     ");
    for (auto x : temp_MaskClose) std::cout <<  static_cast<int>(x) << " ";
    std::cout << "\n";
    MaskClose_ = temp_MaskClose;
}
