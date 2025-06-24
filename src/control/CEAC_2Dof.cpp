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
        lawVive_.setViveData(current_data);
        
        initialized = lawVive_.InitReferencePositions();
        
        if (!initialized) {
            std::cout << "Failed to initialize VIVE reference positions (Attempt " << init_attempts + 1 << "/" << MAX_INIT_ATTEMPTS << "). Retrying..." << std::endl;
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
    robot_->sensors.vive->update();
    auto data = robot_->sensors.vive->get_last_data();
    //std::cout<<data<<std::endl;
    lawVive_.setViveData(data);
    //handleButtons();
    //CheckLimitElbow();
    switch (controlMode_) {
        case 1:
            lawVive_.CEAC_control_Mode1(elbow_vel_,wrist_vel_,Led_color_);
            break;
        case 2:
            lawVive_.CEAC_control_Mode2(elbow_vel_,Led_color_);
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
    robot_->sensors.bnoImu->getEuler(euler_);
    
    // Wrist control
    // if (robot_-> sensors.myoband && !robot_-> sensors.myoband->connected()) {  
    //     printf("Myoband not connected!\n");
    //     return;
    // }
    //else printf("Myoband instance not available!\n");

    //std::vector<int8_t> emgs = robot_-> sensors.myoband->get_emgs();
    std::vector<int32_t> emgs_rms = robot_-> sensors.myoband->get_emgs_rms();

    int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
    int emg_threshold = 130;
    
    int emg_handopen =emgs_rms[0] + emgs_rms[1] + emgs_rms[7];
    int emg_handopen_threshold = 40;

    int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6]+ emgs_rms[7];
    int emg_handclose_threshold = 40;

    printf("EMG values: [0: %d, 1: %d, 2: %d, 3: %d, 4: %d, 5: %d, 6: %d, 7: %d], Hand open: %d, Hand close: %d\n", 
           emgs_rms[0], emgs_rms[1], emgs_rms[2], emgs_rms[3], 
           emgs_rms[4], emgs_rms[5], emgs_rms[6], emgs_rms[7], 
           emg_handopen, emg_handclose);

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
                euler_ref_stab_[2] = euler_[2];
                robot_->joints.wrist_pronation->set_encoder_position(0); // update new target position
            } else {
                mode_ = Mode_CEAC;
                printf("Switched to CEAC Mode\n\n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                //if (robot_->user_feedback.leds) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
                euler_ref_CEAC_[2] = euler_[2];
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
        LowPassFilter(cutoffFrequencyWrist_, euler_[2], euler_ref_CEAC_[2]);
        if (std::abs(euler_[2]-euler_ref_CEAC_[2]) > deadzoneWristRot_) {
            wrist_vel_= p_prono_CEAC_*((euler_[2]-euler_ref_CEAC_[2])-copysign(deadzoneWristRot_,euler_[2]-euler_ref_CEAC_[2]));
            if (wrist_vel_>0) robot_->joints.wrist_pronation->forward(wrist_vel_);
            else robot_->joints.wrist_pronation->backward(-wrist_vel_);
            //printf("wristRotVelocity = %.2f\t \n", wrist_vel_);
        }
        else {
        robot_->joints.wrist_pronation->backward(0);
        }
        break;
    
    case Mode_stab:
        wrist_vel_= -p_prono_stab_*((robot_->joints.wrist_pronation->pos())+(euler_[2]-euler_ref_stab_[2])); 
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
    //SendDataMqtt();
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
    _mqtt.publish("sam/elbowPosition",std::to_string(lawVive_.getElbowAngle()));
    _mqtt.publish("sam/elbowVelocity", std::to_string(lawVive_.getElbowVelocity()));
    _mqtt.publish("sam/execTime", std::to_string(exec_time));
    _mqtt.publish("sam/deadzoneElbow", std::to_string(lawVive_.getDeadzoneElbow()));
    _mqtt.publish("sam/cutoffElbow", std::to_string(lawVive_.getCutoffFrequencyElbow()));
    _mqtt.publish("sam/gain", std::to_string(lawVive_.getElbowGain()));
    _mqtt.publish("sam/y_t",std::to_string(lawVive_.getYt()));
    _mqtt.publish("sam/y_ref",std::to_string(lawVive_.getYref()));
    _mqtt.publish("sam/roll",std::to_string(lawVive_.getRoll()));
    _mqtt.publish("sam/roll_reference",std::to_string(lawVive_.getRollReference()));   
    _mqtt.publish("sam/mode",std::to_string(controlMode_));

    // Add quaternion components
    Eigen::Quaterniond q_control = lawVive_.getQControl();
    _mqtt.publish("sam/q_control/w", std::to_string(q_control.w()));
    _mqtt.publish("sam/q_control/x", std::to_string(q_control.x()));
    _mqtt.publish("sam/q_control/y", std::to_string(q_control.y()));
    _mqtt.publish("sam/q_control/z", std::to_string(q_control.z()));
    
    // Add translation components
    Eigen::Vector3d t_control = lawVive_.getTControl();
    _mqtt.publish("sam/t_control/x", std::to_string(t_control.x()));
    _mqtt.publish("sam/t_control/y", std::to_string(t_control.y()));
    _mqtt.publish("sam/t_control/z", std::to_string(t_control.z()));

    // Add reference quaternion components
    Eigen::Quaterniond q_ref = lawVive_.getQRef();
    _mqtt.publish("sam/q_ref/w", std::to_string(q_ref.w()));
    _mqtt.publish("sam/q_ref/x", std::to_string(q_ref.x()));
    _mqtt.publish("sam/q_ref/y", std::to_string(q_ref.y()));
    _mqtt.publish("sam/q_ref/z", std::to_string(q_ref.z()));

    // Add reference translation components
    Eigen::Vector3d t_ref = lawVive_.getTRef();
    _mqtt.publish("sam/t_ref/x", std::to_string(t_ref.x()));
    _mqtt.publish("sam/t_ref/y", std::to_string(t_ref.y()));
    _mqtt.publish("sam/t_ref/z", std::to_string(t_ref.z()));
}











//// NOT USED

// void CEAC::getQuatIMU()
// {
//     double quat[4];
//     if (b_useExtImu_) {
//         robot_->sensors.ng_imu->get_quat(quat);
//     } else {
//         robot_->sensors.bnoImu->getQuat(quat);
//     }

//     quatForearm_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
//     if (b_useExtImu_) {
//         quatForearm_ = quatForearm_.conjugate();
//     }
// }

// void CEAC::getForarmDeviation()
// {
//     lawImu_.computeJointAngles(quatForearm_);
//     forearm_orientation=lawImu_.getPronoSupAng();

// }
// void CEAC::handleButtons()
// {
//     // Read the button values
//     int btn1Value = robot_->btn1;
//     int btn2Value = robot_->btn2;
//     int btn3Value = robot_->btn3;

//     // Short-term memory for buttons
//     static int prevBtn1Value = 1;
//     static int prevBtn2Value = 1;
//     static int prevBtn3Value = 1;  // HIGH when not pressed

//     // Detect falling edges (button press)
//     bool btn1Pressed = (btn1Value == 0 && prevBtn1Value == 1);
//     bool btn2Pressed = (btn2Value == 0 && prevBtn2Value == 1);
//     bool btn3Pressed = (btn3Value == 0 && prevBtn3Value == 1);
//     // Detect rising edges (button release)
//     bool btn1Released = (btn1Value == 1 && prevBtn1Value == 0);
//     bool btn2Released = (btn2Value == 1 && prevBtn2Value == 0);
//     bool btn3Released = (btn3Value == 1 && prevBtn3Value == 0);

//     // Detect if both buttons 1 and 2 are pressed together
//     bool bothButtonsPressed = (btn1Value == 0 && btn2Value == 0 && (prevBtn1Value == 1 || prevBtn2Value == 1));

//     if (bothButtonsPressed)
//     {
//         // Toggle button mode
//         buttonMode_++;
//         if (buttonMode_ > 7)
//             buttonMode_ = 1;

//         // Map of button modes to descriptions
//         static const std::map<int, std::string> button_dict = {
//             {1, "Default hand control"},
//             {2, "Adjust Gain (elbow)"},
//             {3, "Adjust Cutoff Frequency (elbow)"},
//             {4, "Adjust Deadzone (elbow)"},
//             {5, "Adjust Gain (wrist)"},
//             {6, "Adjust Cutoff Frequency (wrist)"},
//             {7, "Adjust Deadzone (wrist)"}
//         };

//         std::cout << "Button mode changed to " << button_dict.at(buttonMode_) << std::endl;
//     }
//     else
//     {
//         // Handle buttons based on the current button mode
//         switch (buttonMode_)
//         {
//             case 1:
//                 // Mode 1: Default hand control
//                 if (btn1Pressed) {
//                     handActions_[0](); // Open hand
//                     std::cout << "Button 1 pressed: Open hand" << std::endl;
//                 } else if (btn2Pressed) {
//                     handActions_[1](); // Close hand
//                     std::cout << "Button 2 pressed: Close hand" << std::endl;
//                 } else if ((btn1Released || btn2Released) && btn1Value == 1 && btn2Value == 1) {
//                     handActions_[2](); // Stop hand
//                     std::cout << "Buttons released: Stop hand" << std::endl;
//                 }
//                 break;

//             case 2:
//                 // Mode 2: Adjust Gain (elbow)
//                 if (btn1Pressed) {
//                     controlGain_ += 0.1;
//                     std::cout << "Elbow Gain increased to " << controlGain_ << std::endl;
//                 } else if (btn2Pressed) {
//                     controlGain_ -= 0.1;
//                     std::cout << "Elbow Gain decreased to " << controlGain_ << std::endl;
//                 }
//                 // Optionally clamp the gain to a reasonable range
//                 break;

//             case 3:
//                 // Mode 3: Adjust Cutoff Frequency (elbow)
//                 if (btn1Pressed) {
//                     cutoffFrequencyElbow_ += 0.01;
//                     std::cout << "Elbow Cutoff frequency increased to " << cutoffFrequencyElbow_ << " Hz" << std::endl;
//                 } else if (btn2Pressed) {
//                     cutoffFrequencyElbow_ -= 0.01;
//                     std::cout << "Elbow Cutoff frequency decreased to " << cutoffFrequencyElbow_ << " Hz" << std::endl;
//                 }
//                 // Optionally clamp the cutoff frequency between minCutoffFreq and maxCutoffFreq
//                 if (cutoffFrequencyElbow_ < minCutoffFreq)
//                     cutoffFrequencyElbow_ = minCutoffFreq;
//                 if (cutoffFrequencyElbow_ > maxCutoffFreq)
//                     cutoffFrequencyElbow_ = maxCutoffFreq;
//                 break;

//             case 4:
//                 // Mode 4: Adjust Deadzone (elbow)
//                 if (btn1Pressed) {
//                     deadzoneElbow_ += 1.0;
//                     std::cout << "Elbow Deadzone increased to " << deadzoneElbow_ << std::endl;
//                 } else if (btn2Pressed) {
//                     deadzoneElbow_ -= 1.0;
//                     if (deadzoneElbow_ < 0)
//                         deadzoneElbow_ = 0;
//                     std::cout << "Elbow Deadzone decreased to " << deadzoneElbow_ << std::endl;
//                 }
//                 break;

//             case 5:
//                 // Mode 5: Adjust Gain (wrist)
//                 if (btn1Pressed) {
//                     controlGainWrist_ += 0.1;
//                     std::cout << "Wrist Gain increased to " << controlGainWrist_ << std::endl;
//                 } else if (btn2Pressed) {
//                     controlGainWrist_ -= 0.1;
//                     std::cout << "Wrist Gain decreased to " << controlGainWrist_ << std::endl;
//                 }
//                 // Optionally clamp the gain to a reasonable range
//                 break;

//             case 6:
//                 // Mode 6: Adjust Cutoff Frequency (wrist)
//                 if (btn1Pressed) {
//                     cutoffFrequencyWrist_ += 0.01;
//                     std::cout << "Wrist Cutoff frequency increased to " << cutoffFrequencyWrist_ << " Hz" << std::endl;
//                 } else if (btn2Pressed) {
//                     cutoffFrequencyWrist_ -= 0.01;
//                     std::cout << "Wrist Cutoff frequency decreased to " << cutoffFrequencyWrist_ << " Hz" << std::endl;
//                 }
//                 // Optionally clamp the cutoff frequency between minCutoffFreq and maxCutoffFreq
//                 if (cutoffFrequencyWrist_ < minCutoffFreq)
//                     cutoffFrequencyWrist_ = minCutoffFreq;
//                 if (cutoffFrequencyWrist_ > maxCutoffFreq)
//                     cutoffFrequencyWrist_ = maxCutoffFreq;
//                 break;

//             case 7:
//                 // Mode 7: Adjust Deadzone (wrist)
//                 if (btn1Pressed) {
//                     deadzoneWrist_ += 1.0;
//                     std::cout << "Wrist Deadzone increased to " << deadzoneWrist_ << std::endl;
//                 } else if (btn2Pressed) {
//                     deadzoneWrist_ -= 1.0;
//                     if (deadzoneWrist_ < 0)
//                         deadzoneWrist_ = 0;
//                     std::cout << "Wrist Deadzone decreased to " << deadzoneWrist_ << std::endl;
//                 }
//                 break;

//             default:
//                 break;
//         }
//     }

//     // Continuously update reference positions while btn3 is pressed (applies to all modes)
//     if (btn3Value == 0) {
//         // Update reference positions continuously
//         x_ref_ = x_t_;
//         y_ref_ = y_t_;
//         roll_reference_ = roll_;
//         yaw_reference_ = yaw_;
//         initial_roll_reference_ = roll_reference_;
//         // Optionally print message only on falling edge
//         if (btn3Pressed) {
//             std::cout << "Button 3 pressed: Start updating reference positions and orientations" << std::endl;
//         }
//     } else if (btn3Released) {
//         std::cout << "Button 3 released: Stop updating reference positions and orientations" << std::endl;
//     }

//     // Update previous button states
//     prevBtn1Value = btn1Value;
//     prevBtn2Value = btn2Value;
//     prevBtn3Value = btn3Value;
// }