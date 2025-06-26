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
#define samplingPeriod 0.02

CEAC_2Dof::CEAC_2Dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_2Dof.cpp", samplingPeriod)
    , robot_(robot)
{
    // Initialize VIVE listener
    checkVIVE_ = check_ptr(robot_->sensors.vive);
    if(!checkVIVE_) throw std::runtime_error("VIVE Listener not working!");
    // if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl)) || robot_->joints.elbow_flexion->address() == 0x83) 
    // {
    //     throw std::runtime_error("CEAC is missing components");
    // }
    _menu->set_code("CEAC2");
    _menu->set_description("CEAC control mode");
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawVive_.setElbowControlGain(temp);});
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); p_prono_CEAC_=temp;});
    _menu->add_item("gws", "Set stabilisation gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); p_prono_stab_=temp;});
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawVive_.setElbowDeadzone(temp);});
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); deadzoneWristRot_=temp;});
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) { double temp = std::stod(arg); lawVive_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) { double temp = std::stod(arg); lawVive_.setWristCutoffFrequency(temp); });
    _menu->add_item("mode", "Set control mode (1: translation, 2: orientation, 3: combined, 4: button control)", [this](std::string arg) { controlMode_ = std::stoi(arg); });
    _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); emg_handopen_threshold=temp;});
    _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); emg_handclose_threshold=temp;});
}

CEAC_2Dof::~CEAC_2Dof()
{
    stop_and_join();
}

bool CEAC_2Dof::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    if (!robot_->joints.elbow_flexion->is_calibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    }
    robot_->sensors.vive->begin(5005); 
    std::cout << "Setup and calibration done" << std::endl;
    
    // --- Robust Initialization Loop (copied from CEAC.cpp) ---
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 50;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        robot_->sensors.vive->update();
        VIVE_data_t current_data = robot_->sensors.vive->get_last_data();
        //lawVive_.setViveData(current_data);
        robot_->sensors.torso_ngimu->get_euler(euler_ref_CEAC_torso_);
        lawVive_.setNG_IMUData(euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[2]);
        initialized = lawVive_.InitReferencePositions(0); // 0 for Ng IMU, 1 for VIVE
        
        if (!initialized) {
            std::cout << "Failed to initialize VIVE or NG IMU reference positions (Attempt " << init_attempts + 1 << "/" << MAX_INIT_ATTEMPTS << "). Retrying..." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            init_attempts++;
        }
    }
    
    if (!initialized) {
        std::cout << "Failed to initialize VIVE reference positions after " << MAX_INIT_ATTEMPTS << " attempts. Check VIVE system and tracker visibility." << std::endl;
        return false;
    }
    // --- End Robust Initialization ---
    
    std::cout << "Reference positions initialized successfully" << std::endl;
    startTime_ = clock::now();
    exec_time = samplingPeriod * 0.000001; 
    return true;
}

void CEAC_2Dof::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);

    _output_file.close();
}

void CEAC_2Dof::loop(double dt, clock::time_point time)
{
    // robot_->sensors.vive->update();
    // auto data = robot_->sensors.vive->get_last_data();
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);
    lawVive_.setNG_IMUData(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    //std::cout<<data<<std::endl;
    //lawVive_.setViveData(data);

    //handleButtons();
    //CheckLimitElbow();
    switch (controlMode_) {
        case 1:
            lawVive_.CEAC_control_Mode1(elbow_vel_,wrist_vel_,Led_color_);
            break;
        case 2:
            lawVive_.CEAC_control_Mode2(0,elbow_vel_,Led_color_);
            break;
        case 3:
            lawVive_.CEAC_control_Mode3(elbow_vel_,wrist_vel_,Led_color_);
            break;
        case 4:
            lawVive_.CEAC_control_Mode4(elbow_vel_,wrist_vel_,Led_color_);
            break;
        case 5: //Mode that also controls the cybathlon wrist prosthesis
            lawVive_.CEAC_control_Mode5(elbow_vel_,wrist_vel_,Led_color_);
            break;
    }
    lawVive_.setExecTime(std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count());
    
    // Set elbow velocity
    robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    // Set wrist velocity
    // if(wrist_vel_>=0) robot_->joints.wrist_pronation->forward(wrist_vel_);
    // else robot_->joints.wrist_pronation->backward(wrist_vel_);
    // Sey LEDs
    //robot_->user_feedback.leds->set(Led_color_, 11);



    // WRIST CONTROL
    robot_->sensors.bnoImu->getEuler(euler_hand_);
    
    // Wrist control
    // if (robot_-> sensors.myoband && !robot_-> sensors.myoband->connected()) {  
    //     printf("Myoband not connected!\n");
    //     return;
    // }
    //else printf("Myoband instance not available!\n");

    //std::vector<int8_t> emgs = robot_-> sensors.myoband->get_emgs();
    emgs_rms = robot_-> sensors.myoband->get_emgs_rms();

    int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
    int emg_threshold = 130;
    
    int emg_handopen =emgs_rms[0] + emgs_rms[1]+ emgs_rms[2] + emgs_rms[7];

    int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6]+ emgs_rms[7];

    // printf("EMG values: [0: %d, 1: %d, 2: %d, 3: %d, 4: %d, 5: %d, 6: %d, 7: %d], Hand open: %d, Hand close: %d\n", 
    //        emgs_rms[0], emgs_rms[1], emgs_rms[2], emgs_rms[3], 
    //        emgs_rms[4], emgs_rms[5], emgs_rms[6], emgs_rms[7], 
    //        emg_handopen, emg_handclose);

    if (above_threshold_counter_mode_ < 0) {above_threshold_counter_mode_=0;}

    if (emg_sum > emg_threshold) {
        above_threshold_counter_mode_++;
        if(above_threshold_counter_handclose_>0) above_threshold_counter_handclose_--;
        if(above_threshold_counter_handopen_>0) above_threshold_counter_handopen_--;
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_) {
            // Switch mode after enough cycles above threshold
            if (mode_ == Mode_CEAC) {
                mode_ = Mode_stab;
                printf("Switched to Stabilization Mode\n\n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ);
                //if (robot_->user_feedback.leds) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
                euler_ref_stab_hand_[2] = euler_hand_[2];
                robot_->joints.wrist_pronation->set_encoder_position(0); // update new target position
            } else {
                mode_ = Mode_CEAC;
                printf("Switched to CEAC Mode\n\n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                //if (robot_->user_feedback.leds) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
                euler_ref_CEAC_hand_[2] = euler_hand_[2];
            }
            above_threshold_counter_mode_ = 0; //-threshold_cycles_; // Reset counter to negative value so that it takes extra time to switch again to avoid double switching
        }
    }
    else {// if emg_sum < emg_threshold
        if (above_threshold_counter_mode_ > 0) above_threshold_counter_mode_--;
        
        // only if no strong co-contraction: check for hand close/open
        if (emg_handclose > emg_handclose_threshold){
            above_threshold_counter_handclose_++;
            if (above_threshold_counter_handclose_ > 0) above_threshold_counter_handopen_--;
            if (above_threshold_counter_handclose_ >= threshold_cycles_handclose_) {
                printf("Gesture <In> detected. Close rsl steeper hand. \n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::QUADRUPLE_BUZZ);
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
                above_threshold_counter_handclose_ = 0; 
            }
        }
        else {
            above_threshold_counter_handclose_= above_threshold_counter_handclose_-0.5;
        }
        if (emg_handopen > emg_handopen_threshold){
            above_threshold_counter_handopen_++;
            if (above_threshold_counter_handclose_ > 0) above_threshold_counter_handopen_--;
            if (above_threshold_counter_handopen_ >= threshold_cycles_handopen_) {
                printf("Gesture <Out> detected. Open rsl steeper hand. \n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
                above_threshold_counter_handopen_ = 0; 
            }
        }
        else {
            above_threshold_counter_handopen_=above_threshold_counter_handopen_-0.5;
        }
    } 
    switch (mode_)
    {
    case Mode_CEAC:
        LowPassFilter(cutoffFrequencyWrist_, euler_hand_[2], euler_ref_CEAC_hand_[2]);
        if (std::abs(euler_hand_[2]-euler_ref_CEAC_hand_[2]) > deadzoneWristRot_) {
            wrist_vel_= p_prono_CEAC_*((euler_hand_[2]-euler_ref_CEAC_hand_[2])-copysign(deadzoneWristRot_,euler_hand_[2]-euler_ref_CEAC_hand_[2]));
            if (wrist_vel_>0) robot_->joints.wrist_pronation->forward(wrist_vel_);
            else robot_->joints.wrist_pronation->backward(-wrist_vel_);
            //printf("wristRotVelocity = %.2f\t \n", wrist_vel_);
        }
        else {
        robot_->joints.wrist_pronation->backward(0);
        }
        break;
    
    case Mode_stab:
        wrist_vel_= -p_prono_stab_*((robot_->joints.wrist_pronation->pos())+(euler_hand_[2]-euler_ref_stab_hand_[2])); 
        if (wrist_vel_>0) robot_->joints.wrist_pronation->forward(wrist_vel_);
        else robot_->joints.wrist_pronation->backward(-wrist_vel_);
        break;
    }

    // lightshow
    if (robot_->user_feedback.leds) {
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_mode_/threshold_cycles_mode_);} //10);}
        else if (mode_ == Mode_CEAC) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
        else if (mode_ == Mode_stab) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
    }



    // Sey LEDs
    //robot_->user_feedback.leds->set(Led_color_, 11);
    SendDataMqtt();
    startTime_ = clock::now();
}

void CEAC_2Dof::CheckLimitElbow()
{
    //std::cout << "Elbow angle: " << robot_->joints.elbow_flexion->pos() << std::endl;
    if (robot_->joints.elbow_flexion->pos()<=0.0)//robot_->joints.elbow_flexion->get_max_angle())
    {
        flex_limit_ = true;
        std::cout << "Extension LIMIT !!!" << std::endl;

    }
    else if(robot_->joints.elbow_flexion->pos()>=123.0)//robot_->joints.elbow_flexion->get_min_angle())
    {
        ext_limit_ = true;
        std::cout << "Flexion LIMIT !!!" << std::endl;
    }
    else
    {
        ext_limit_ = false;
        flex_limit_ = false;
    }
    lawVive_.setFlexLimit(flex_limit_);
    lawVive_.setExtLimit(ext_limit_);
}

void CEAC_2Dof::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = samplingPeriod / (tau + samplingPeriod);
    output = alpha * input + (1.0 - alpha) * output;
}
void CEAC_2Dof::SendDataMqtt()
{   
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms[i]));
    }
}