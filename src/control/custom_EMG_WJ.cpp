// pure EMG-based control for wrist and elbow joints and grasping
// to compare with other methods

// goal: only switch after several cycles above threshold co-contr, but actuate grasping immediately

#include "custom_EMG_WJ.h"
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

custom_EMG_WJ::custom_EMG_WJ(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("custom_EMG_WJ.cpp", samplingPeriod)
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
    //     throw std::runtime_error("CEAC is missing components");
    // }
    _menu->set_code("customEMG");
    _menu->set_description("WK and JK EMG for Experiment");
    _menu->add_item("ge", "Set gain ELBOW", [this](std::string arg){double temp = std::stod(arg); elbow_gain_ = temp;});
    _menu->add_item("gwr", "Set gain WRIST rot", [this](std::string arg){double temp = std::stod(arg); wrist_rot_gain_ = temp;});
    _menu->add_item("gwd", "Set gain WRIST dev", [this](std::string arg){double temp = std::stod(arg); wrist_dev_gain_ = temp;});

    _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); emg_handopen_threshold=temp;});
    _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); emg_handclose_threshold=temp;});
}

custom_EMG_WJ::~custom_EMG_WJ()
{
    stop_and_join();
}

bool custom_EMG_WJ::setup()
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

    if (check_ptr(robot_-> sensors.myoband)) {printf("Myoband connected!\n");}
    
    startTime_ = clock::now();
    exec_time = samplingPeriod * 0.000001; 
    return true;
}

void custom_EMG_WJ::cleanup()
{
    // Stop all joints
    robot_->joints.elbow_flexion->forward(0);
    robot_->joints.wrist_pronation->forward(0);
    //robot_->joints.wrist_flexion->forward(0);
    robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 0, 0);
    // Reset LEDs
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void custom_EMG_WJ::loop(double dt, clock::time_point time)
{

    //std::vector<int8_t> emgs = robot_-> sensors.myoband->get_emgs();
    emgs_rms = robot_-> sensors.myoband->get_emgs_rms();

    int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
    int emg_threshold = 130;
    
    int emg_handopen =emgs_rms[0] + emgs_rms[1]+ emgs_rms[2];

    int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6];

    // printf("EMG values: [0: %d, 1: %d, 2: %d, 3: %d, 4: %d, 5: %d, 6: %d, 7: %d], Hand open: %d, Hand close: %d\n", 
    //        emgs_rms[0], emgs_rms[1], emgs_rms[2], emgs_rms[3], 
    //        emgs_rms[4], emgs_rms[5], emgs_rms[6], emgs_rms[7], 
    //        emg_handopen, emg_handclose);

    // Wrist control
    // if (robot_-> sensors.myoband && !robot_-> sensors.myoband->connected()) {  
    //     printf("Myoband not connected!\n");
    //     return;
    // }
    //else printf("Myoband instance not available!\n");

    // Stop all joints, if joint is needed: overwrite later. -> ruckliges behaviour?
    /*
    robot_->joints.elbow_flexion->set_velocity_safe(0);
    robot_->joints.wrist_pronation->set_velocity_safe(0);
    //robot_->joints.wrist_flexion->set_velocity_safe(0);
    robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 0, 0);
    */

    // Mode switching logic based on overall EMG activity
    if (emg_sum > emg_threshold) {
        // EMG activity detected - increment mode switching counter
        above_threshold_counter_mode_++;
        
        // Check if we've exceeded the threshold to switch modes
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_) {
            // Determine which mode we're switching to
            switch (active_joint_)
            {
            case elbow_active:
                active_joint_ = wrist_rot_active;
                printf("Switched active joint: wrist_rot_active \n\n");
                break;
            
            case wrist_rot_active:
                if (check_ptr(robot_->joints.wrist_flexion)) {
                    active_joint_ = wrist_dev_active;
                    printf("Switched active joint: wrist_dev_active \n\n");
                } else {
                    if (check_ptr(robot_->joints.hand_rsl)) {
                    active_joint_ = hand_active;
                    printf("Switched active joint: hand_active \n\n");
                    } else {
                    active_joint_ = elbow_active;
                    printf("Switched active joint: elbow_active \n\n");
                    }
                }
                break;

            case wrist_dev_active:
                if (check_ptr(robot_->joints.hand_rsl)) {
                    active_joint_ = hand_active;
                    printf("Switched active joint: hand_active \n\n");
                    } else {
                    active_joint_ = elbow_active;
                    printf("Switched active joint: elbow_active \n\n");
                    }
                break;

            case hand_active:
                active_joint_ = elbow_active;
                printf("Switched active joint: elbow_active \n\n");
                break;
            
            default:
                printf("WTF. Something got messed up with the modes. Help! How did I even get here?");
                break;
            }
            
            robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ);
           
            above_threshold_counter_mode_ = 0;
        }
    } else {
        // No significant EMG activity - decay mode switching counter
        above_threshold_counter_mode_ = std::max(0, above_threshold_counter_mode_ - 1);
        
        switch (active_joint_) {

        case elbow_active:
        robot_->joints.wrist_pronation->forward(0);
        //robot_->joints.wrist_flexion->forward(0); // no wrist 2nd DOF
        robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 0, 0);

        if (emg_handopen > emg_handopen_threshold && emg_sum < emg_threshold/5 *4) { // ggf.: emg_sum < emg_threshold/3*2
            robot_->joints.elbow_flexion->forward(elbow_gain_);
        }
        else if (emg_handclose > emg_handclose_threshold && emg_sum < emg_threshold/5 * 4) {
            robot_->joints.elbow_flexion->backward(elbow_gain_);
        }
        else { // stop movement
            robot_->joints.elbow_flexion->forward(0);
        }
        break;

        case wrist_rot_active:
        robot_->joints.elbow_flexion->forward(0);
        //robot_->joints.wrist_flexion->forward(0); // no wrist 2nd DOF
        robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 0, 0);
        if (emg_handopen > emg_handopen_threshold && emg_sum < emg_threshold) {
            robot_->joints.wrist_pronation->forward(wrist_rot_gain_);
        }
        else if (emg_handclose > emg_handclose_threshold && emg_sum < emg_threshold) {
            robot_->joints.wrist_pronation->backward(wrist_rot_gain_);
        }
        else { // stop movement
            robot_->joints.wrist_pronation->forward(0);
        }
        break;

        case wrist_dev_active:
        robot_->joints.elbow_flexion->forward(0);
        robot_->joints.wrist_pronation->forward(0);
        robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 0, 0);
        if (emg_handopen > emg_handopen_threshold && emg_sum < emg_threshold) {
            robot_->joints.wrist_flexion->forward(wrist_dev_gain_);
        }
        else if (emg_handclose > emg_handclose_threshold && emg_sum < emg_threshold) {
            robot_->joints.wrist_flexion->backward(wrist_dev_gain_);
        }
        else { // stop movement
            robot_->joints.wrist_flexion->forward(0);
        }
        break;

        case hand_active:
        robot_->joints.elbow_flexion->forward(0);
        robot_->joints.wrist_pronation->forward(0);
        //robot_->joints.wrist_flexion->forward(0); // no wrist 2nd DOF
        if (emg_handopen > emg_handopen_threshold && emg_sum < emg_threshold) {
            robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4); // Open hand
        }
        else if (emg_handclose > emg_handclose_threshold && emg_sum < emg_threshold) {
            robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4); // Close hand
        }
        else { // stop movement
            robot_->joints.elbow_flexion->forward(0);
            robot_->joints.wrist_pronation->forward(0);
            //robot_->joints.wrist_flexion->forward(0); // no wrist 2nd DOF
            robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 0, 0);
        }
        break;
    }
    }

    // lightshow
    if (robot_->user_feedback.leds) {
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_mode_/threshold_cycles_mode_);} //10);}
        else if (active_joint_ == elbow_active) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
        else if (active_joint_ == wrist_rot_active) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
        else if (active_joint_ == wrist_dev_active) {robot_->user_feedback.leds->set(LedStrip::yellow, 10);}
        else if (active_joint_ == hand_active) {robot_->user_feedback.leds->set(LedStrip::white, 10);}
    }

    // Sey LEDs
    //robot_->user_feedback.leds->set(Led_color_, 11);
    SendDataMqtt();
    startTime_ = clock::now();
}

void custom_EMG_WJ::CheckLimitElbow()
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

void custom_EMG_WJ::LowPassFilter(double cutoffFrequency, auto input, auto& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = samplingPeriod / (tau + samplingPeriod);
    output = alpha * input + (1.0 - alpha) * output;
}
void custom_EMG_WJ::SendDataMqtt()
{   
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms[i]));
    }
}