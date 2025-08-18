#include "CEAC_elb_switch.h"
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

CEAC_elb_switch::CEAC_elb_switch(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_elb_switch.cpp", samplingPeriod)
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
    _menu->set_code("CEACelb");
    _menu->set_description("CEAC with state switch for elbow");
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawVive_.setElbowControlGain(temp);});
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); p_prono_CEAC_=temp;});
    _menu->add_item("gw2", "Set gain CEAC WRIST 2", [this](std::string arg){double temp = std::stod(arg); p_prono_CEAC2_=temp;});
    _menu->add_item("gws", "Set stabilisation gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); p_prono_stab_=temp;});
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawVive_.setElbowDeadzone(temp);});
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); deadzoneWristRot_=temp;});
    _menu->add_item("dw2", "Set deadzone CEAC WRIST 2", [this](std::string arg){double temp = std::stod(arg); deadzoneWristRot2_=temp;});
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) { double temp = std::stod(arg); lawVive_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) { double temp = std::stod(arg); cutoffFrequencyWrist_=temp; });
    _menu->add_item("fw2", "Set cutoff frequency for the wrist 2", [this](std::string arg) { double temp = std::stod(arg); cutoffFrequencyWrist2_=temp; });
    _menu->add_item("mode", "Set control mode (1: translation, 2: orientation, 3: combined, 4: button control)", [this](std::string arg) { controlMode_ = std::stoi(arg); });
    _menu->add_item("no", "Number of cycles to open", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handopen_=temp;});
    _menu->add_item("nc", "Number of cycles to close", [this](std::string arg){double temp = std::stod(arg); threshold_cycles_handclose_=temp;});
    _menu->add_item("to", "Threshold to open", [this](std::string arg){double temp = std::stod(arg); emg_handopen_threshold=temp;});
    _menu->add_item("tc", "Threshold to close", [this](std::string arg){double temp = std::stod(arg); emg_handclose_threshold=temp;});
}

CEAC_elb_switch::~CEAC_elb_switch()
{
    stop_and_join();
}

bool CEAC_elb_switch::setup()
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
    
    // --- Robust Initialization Loop (copied from CEAC.cpp) ---
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 50;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS) {
        //robot_->sensors.vive->update();
        //VIVE_data_t current_data = robot_->sensors.vive->get_last_data();
        //lawVive_.setViveData(current_data);
        robot_->sensors.torso_ngimu->get_euler(euler_ref_CEAC_torso_);
        lawVive_.setNG_IMUData(euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[2]);
        initialized = lawVive_.InitReferencePositions(0); // 0 for Ng IMU, 1 for VIVE
        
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
    startTime_ = clock::now();
    exec_time = samplingPeriod * 0.000001; 
    return true;
}

void CEAC_elb_switch::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}


void CEAC_elb_switch::loop_old(double dt, clock::time_point time)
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

    above_threshold_counter_mode_ = std::max(0, above_threshold_counter_mode_);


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
        case 2: // this is the one that is actually used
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
    

// Double input detection logic, activates/deactivates elbow velocity based on EMG input
switch (double_input_state_) {
    case doubleInp_idle:
        if (emg_sum > emg_threshold) {
            double_input_counter_++;
            if (double_input_counter_ >= min_cycles_high) {
                double_input_state_ = doubleInp_first_high;
                double_input_counter_ = 0;
            }
        } else {
            double_input_counter_ = 0;
        }
        break;
    case doubleInp_first_high:
        if (emg_sum < emg_threshold) {
            double_input_counter_++;
        }
        else {
            double_input_counter_--;
        }
        if (double_input_counter_ <= -min_cycles_low){
            double_input_state_ = doubleInp_idle;
            double_input_counter_ = 0;
        }
        if (double_input_counter_ >= min_cycles_low) {
            double_input_state_ = doubleInp_mid_low;
            double_input_counter_ = 0;
        }
        break;
    case doubleInp_mid_low:
        if (emg_sum > emg_threshold) {
            double_input_counter_++;
            }
        else {
            double_input_counter_--;
        }
        if (double_input_counter_ <= -min_cycles_high){
                double_input_state_ = doubleInp_idle;
                double_input_counter_ = 0;
            }
        if (double_input_counter_ >= min_cycles_high) {
                double_input_state_ = doubleInp_second_high;
                double_input_counter_ = 0;
        }
        break;
    case doubleInp_second_high:
        if (emg_sum < emg_threshold) {
            double_input_counter_++;
        }
        else {
            double_input_counter_--;
        }
        if (double_input_counter_ <= -min_cycles_low){
            double_input_state_ = doubleInp_idle;
            double_input_counter_ = 0;
        }
        if (double_input_counter_ >= min_cycles_low) {
            double_input_state_ = doubleInp_end_low;
            double_input_counter_ = 0;
        }
        break;
    case doubleInp_end_low: // double contr detected.
        printf("Double co-contraction detected!\n");
        elbow_active_ = !elbow_active_; // Toggle elbow activation state
        double_input_state_ = doubleInp_idle;
        robot_->user_feedback.buzzer->makeNoise(Buzzer::QUADRUPLE_BUZZ);
        break;
}
robot_->joints.elbow_flexion->set_velocity_safe(elbow_active_*elbow_vel_); // elbow_active_ is either 0 or 1

/*
    // Set elbow velocity (only when no co-contraction)
    if (emg_sum > emg_threshold) { // above_threshold_counter_mode_ >= threshold_cycles_mode_
        robot_->joints.elbow_flexion->set_velocity_safe(0);
    }
    else { // if EMG sum smaller threshold
        robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    }
*/
    // Set elbow velocity (but have CCC when EMG is above threshold by setting f_c to 0 (I hope the reference posture is updated accordingly))
    // elbow velocity is set activated/deactivated above in the switch/case

    if (emg_sum > emg_threshold) { // above_threshold_counter_mode_ >= threshold_cycles_mode_
        lawVive_.setElbowCutoffFrequency(0);
        lawVive_.setElbowControlGain(lawVive_.getElbowGain()*1.1); // the longer you keep co-contracted, the higher the gain
    }
    else { // if EMG sum smaller threshold
        lawVive_.setElbowCutoffFrequency(0.1); // (hardcoded = bähh, but this is just a test)
        lawVive_.setElbowControlGain(lawVive_.getElbowGain()*10 / 11); // once you release the co-contraction, the gain falls again
    }


    if (lawVive_.getElbowGain() < 3 && lawVive_.getElbowGain() > 0) {
        lawVive_.setElbowControlGain(3);
    }
    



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
            bool switching_to_AntiCEAC = (elb_mode_ == elb_Mode_CEAC);
            elb_mode_ = switching_to_AntiCEAC ? elb_Mode_AntiCEAC : elb_Mode_CEAC;
            
            // Provide user feedback
            printf("Switched to %s elb_Mode\n\n", switching_to_AntiCEAC ? "AntiCEAC" : "CEAC");
            robot_->user_feedback.buzzer->makeNoise(switching_to_AntiCEAC ? Buzzer::STANDARD_BUZZ : Buzzer::DOUBLE_BUZZ);
            // Re-initialize IMU after mode switch
            //robot_->sensors.bnoImu->initDevice();

            //std::this_thread::sleep_for(std::chrono::milliseconds(100));
            
            // Mode-specific initialization
            if (switching_to_AntiCEAC) {
                // no switching to try out locked ref position
                lawVive_.setElbowControlGain(3); // 3 is gain for CEAC as defined in lawVive.h

                // Reset wrist encoder position for stabilization mode
                /*
                robot_->joints.wrist_pronation->set_encoder_position(0);
                euler_ref_stab_hand_[2] = euler_hand_[2];
                */
            } else {
                lawVive_.setElbowControlGain(3); // 3 is gain for CEAC as defined in lawVive.h

                /*
                // Set reference orientation for CEAC mode
                euler_ref_CEAC_hand_[2] = euler_hand_[2];
                */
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
    switch (elb_mode_) {
        case elb_Mode_CEAC:
        //lawVive_.setElbowControlGain(3); // gain is set when switching
        ;
            // wrist is not actuated
            /*
            // CEAC mode: Control wrist based on hand orientation relative to reference
            
            // Apply deadzone to prevent jitter around reference position
            // Wrst velocity from hand IMU
            LowPassFilter(cutoffFrequencyWrist_, euler_hand_[2], euler_ref_CEAC_hand_[2]);
            if (std::abs(euler_hand_[2] - euler_ref_CEAC_hand_[2]) > deadzoneWristRot_) {
                // Calculate velocity with deadzone compensation
                wrist_vel_ = p_prono_CEAC_ * ((euler_hand_[2] - euler_ref_CEAC_hand_[2]) - 
                        copysign(deadzoneWristRot_, euler_hand_[2] - euler_ref_CEAC_hand_[2]));
            } else {
                // Within deadzone - stop wrist movement
                wrist_vel_=0;
            }
            // Wrist velocity from torso IMU
            LowPassFilter(cutoffFrequencyWrist2_, euler_torso_[1], euler_ref_CEAC_torso_[1]);
            if (std::abs(euler_torso_[1] - euler_ref_CEAC_torso_[1]) > deadzoneWristRot2_) {

                wrist_vel_torso_ = -p_prono_CEAC2_ * ((euler_torso_[1] - euler_ref_CEAC_torso_[1]) - 
                        copysign(deadzoneWristRot2_, euler_torso_[1] - euler_ref_CEAC_torso_[1]));
            } else {
                // Within deadzone - stop wrist movement
                wrist_vel_torso_=0;
            }
            wrist_vel_combined_ = wrist_vel_torso_+wrist_vel_;
            if(wrist_vel_combined_>0) robot_->joints.wrist_pronation->forward(std::min(127.0,wrist_vel_combined_));
            else robot_->joints.wrist_pronation->backward(std::min(127.0,-wrist_vel_combined_));
            printf("torso side bend: %.2f, hand rot: %.2f, wrist vel1: %.2f, wrist vel2: %.2f, wrist vel cmobined: %.2f\n",euler_torso_[1],euler_hand_[2], wrist_vel_,wrist_vel_torso_,wrist_vel_combined_);
            //printf("BNO z rot: %.2f, CEAC reference: %.2f, wirst velocity command: %.2f\n",euler_hand_[2],euler_ref_CEAC_hand_[2],wrist_vel_);
            break;
            */
            
        case elb_Mode_AntiCEAC:
        // lawVive_.setElbowControlGain(-3); // gain is set when switching
        ;
            // wrist is not actuated 
            /*
            wrist_vel_ = -p_prono_stab_ * (robot_->joints.wrist_pronation->pos() + (euler_hand_[2]-euler_ref_stab_hand_[2]));
            // Apply stabilization velocity commands
            if(wrist_vel_>0) robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_));
            else robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
            //printf("Wrist vel: %.2f\n",wrist_vel_);
            printf("BNO z rot: %.2f, stabilizing reference: %.2f, wirst velocity command: %.2f\n",euler_hand_[2],euler_ref_stab_hand_[2],wrist_vel_);
            break;
            */
    }

//// for wrist: always CEAC
    // CEAC mode: Control wrist based on hand orientation relative to reference
            
    // Apply deadzone to prevent jitter around reference position
    // Wrist velocity from hand IMU
    LowPassFilter(cutoffFrequencyWrist_, euler_hand_[2], euler_ref_CEAC_hand_[2]);
    if (std::abs(euler_hand_[2] - euler_ref_CEAC_hand_[2]) > deadzoneWristRot_) {
        // Calculate velocity with deadzone compensation
        wrist_vel_ = p_prono_CEAC_ * ((euler_hand_[2] - euler_ref_CEAC_hand_[2]) - 
        copysign(deadzoneWristRot_, euler_hand_[2] - euler_ref_CEAC_hand_[2]));
    } else {
        // Within deadzone - stop wrist movement
        wrist_vel_=0;
        }
    if(wrist_vel_>0) robot_->joints.wrist_pronation->forward(std::min(127.0,wrist_vel_));
    else robot_->joints.wrist_pronation->backward(std::min(127.0,-wrist_vel_));
    printf("BNO z rot: %.2f, CEAC reference: %.2f, wirst velocity command: %.2f\n",euler_hand_[2],euler_ref_CEAC_hand_[2],wrist_vel_);
//// End of wrist control

    // lightshow
    if (robot_->user_feedback.leds) {
        if (above_threshold_counter_mode_ >= threshold_cycles_mode_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_mode_/threshold_cycles_mode_);} //10);}
        else if (elb_mode_ == elb_Mode_CEAC) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
        else if (elb_mode_ == elb_Mode_AntiCEAC) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
    }



    // Sey LEDs
    //robot_->user_feedback.leds->set(Led_color_, 11);
    SendDataMqtt();
    startTime_ = clock::now();
    
}

void CEAC_elb_switch::loop(double dt, clock::time_point time) // new loop sticking to cybathlon loop
{
    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};
    static bool b_isElbowMoving = false;
    static bool b_isWristMoving = false;
    static bool b_isWristCccActive = false;

    // Read and filter EMG signal

    // get EMG values from MyoBand
    emgs_rms = robot_-> sensors.myoband->get_emgs_rms();

    int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
    int emg_threshold = 130;
    int emg_handopen = emgs_rms[0] + emgs_rms[1]+ emgs_rms[2];
    int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6];

    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];
        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = 0; j < c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (c_applyEmgFilter) {
        for (int i = 0; i < c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }

    SendDataMqtt();

    // 2 EMG signals are extracted from all 8 electrodes of the Myo Band: Channel A (inside move), Channel B (outside move), Overall Sum
    processEMG(sum_emg);

    // elbow control

    // wrist control (both DOF coupled)

    // hand control

}

void CEAC_elb_switch::CheckLimitElbow()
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

void CEAC_elb_switch::LowPassFilter(double cutoffFrequency, auto input, auto& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = samplingPeriod / (tau + samplingPeriod);
    output = alpha * input + (1.0 - alpha) * output;
}
void CEAC_elb_switch::SendDataMqtt(int c_nElectrodes) // c_nElectrodes = 8 at Myo Band
{   
    /*
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms[i]));
    } */ // buggy mqtt, one electrode missing

    // Publish EMG values with MQTT
    for (int i = 0; i < c_nElectrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgs_rms_[i]));
        std::cout << emgs_rms_[i] << "\t";
    }
    std::cout << std::endl;
}

// from Cybathlon.cpp, slight changes
void CEAC_elb_switch::processEMG(int emg_sum)
{

    // get EMG values from MyoBand
    emgs_rms = robot_-> sensors.myoband->get_emgs_rms();

    int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
    int emg_threshold = 130;
    int emg_handopen = emgs_rms[0] + emgs_rms[1]+ emgs_rms[2];
    int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6];
    
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)

    // Valid duration ranges for contraction and release phases
    // probably required a factor 2 (as added) to adjust from 0.04 to 0.02 seconds loop time
    const int contractMinDuration = 2* 80 / 40;   // 50 / 25
    const int contractMaxDuration = 2* 240 / 40;  // 200 / 25
    const int releaseMinDuration = 2* 80 / 40;    // 50 / 25
    const int releaseMaxDuration = 2* 320 / 40;   // 200 / 25
    // Current state in state machine detecting multiple contractions
    static int cocontr_state_ = cocontr_idle;
    static int currStateDuration = 0;  // Duration of current state


    // CONTRACTION STATE MACHINE
    // state machine logic (highest level) not state-based, but input-based

    // Sum of all EMG -> high-level control
    // Christophe: single contraction would be less energy consuming
    if (emg_sum > emg_threshold)
    {
        switch (cocontr_state_)
        {
        case cocontr_idle:                      // Neutral state
            cocontr_state_ = cocontr_first_high; // Start first contraction
            printf("state switch: cocontr_idle -> cocontr_first_high\n\n");
            currStateDuration = 1;
            break;
        case cocontr_first_high: // Contraction ongoing
            if (currStateDuration > contractMaxDuration)
            {                                 // Contraction is too long
                cocontr_state_ = cocontr_hold; // Go to "held contraction" state
                printf("state switch: cocontr_first_high -> cocontr_hold\n\n");
            }
            else
            {                        //?
                currStateDuration++; // Increase current contraction duration
            }
            break;
        case cocontr_second_high: // Contraction ongoing
            if (currStateDuration > contractMaxDuration)
            { // Contraction is too long
                cocontr_state_ = cocontr_short_hold;
                printf("state switch: cocontr_second_high -> cocontr_short_hold\n\n");
        case cocontr_low_again:

        case cocontr_again_low_again: // Release just stopped (first or second)
            if (currStateDuration < releaseMinDuration) { // Release was too short
                cocontr_state_ = cocontr_idle; // Go back to neutral state
                printf("state switch: cocontr_again_low_again -> cocontr_idle\n\n");
                currStateDuration = 0;
            }
            else
            {
                currStateDuration = 1; // Start next contraction
                cocontr_state_ = (cocontr_state_ == cocontr_low_again ? cocontr_second_high : cocontr_short_hold);
            }
            break;
        case cocontr_hold: // Held contraction, keep state
            printf("no state switch, keep holding tight\n\n");
            break;
        case cocontr_short_hold: // Held contraction, keep state
            printf("no state switch, keep short-holding tight\n\n");
            break;
        default:
            cocontr_state_ = cocontr_idle;
            currStateDuration = 0;
            break;
            }
            // No contraction
        }
    }
        else if (emg_sum < emg_threshold)
        {
            switch (cocontr_state_)
            {
            case cocontr_hold:                // Held contraction just stopped
                cocontr_state_ = cocontr_idle; // Go back to neutral state
                printf("state switch: cocontr_hold -> cocontr_idle\n\n");
                currStateDuration = 0;
                break;
            case cocontr_first_high: // Contraction just stopped (first, second or third)
                if (currStateDuration < contractMinDuration)
                {                                 // Contraction was too short
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    printf("state switch: cocontr_first_high -> cocontr_idle\n\n");
                    currStateDuration = 0;
                }
                else
                {
                    currStateDuration = 1; // Start first release
                    cocontr_state_ = cocontr_low_again;
                    printf("state switch: cocontr_first_high -> cocontr_low_again\n\n");
                }
                break;
            case cocontr_second_high:
                if (currStateDuration < contractMinDuration)
                {                                 // Contraction was too short
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    printf("state switch: cocontr_second_high -> cocontr_idle\n\n");
                    currStateDuration = 0;
                }
                else
                {
                    currStateDuration = 1; // Start first release
                    cocontr_state_ = cocontr_again_low_again;
                    printf("state switch: cocontr_second_high -> cocontr_again_low_again\n\n");
                }
                break;
            case cocontr_low_again: // First release ongoing
                if (currStateDuration > releaseMaxDuration)
                {                                 // Release is too long
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    printf("state switch: cocontr_low_again -> cocontr_idle\n\n");
                    currStateDuration = 0;
                }
                else
                {
                    currStateDuration++;
                }
                break;
            case cocontr_again_low_again: // Second release ongoing
                if (currStateDuration > releaseMaxDuration)
                { //? leave out  // Not followed by third contraction
                    cocontr_state_ = cocontr_idle;
                    printf("state switch: cocontr_again_low_again -> cocontr_idle\n\n");
                    currStateDuration = 0;
                }
                else
                {
                    currStateDuration++;
                }
                break;
            default:
                cocontr_state_ = cocontr_idle;
                currStateDuration = 0;
                break;
            }
        }
}