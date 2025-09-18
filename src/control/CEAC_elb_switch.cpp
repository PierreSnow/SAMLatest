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
#include <thread>
#include <chrono>
#define samplingPeriod 0.04 // used to be 0.02

#include <iostream>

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

    _menu->add_item("thco", "Threshold cocontraction", [this](std::string arg){double temp = std::stod(arg); emg_threshold_=temp; original_emg_threshold_=temp;});
    _menu->add_item("pemg", "print emg", [this](std::string arg){bool temp = std::stod(arg); print_emg_sum_=temp;}); // when set to "1" before loop is run ("start"), causes weird error
    _menu->add_item("decthr", "Decay of Hold-Threshold", [this](std::string arg){bool temp = std::stod(arg); emg_threshold_decay_=temp;});
 
    _menu->add_item("thprint", "print current thresholds", [this](std::string){
        std::cout << "Cocontr Threshold: ";
        std::cout << static_cast<int>(emg_threshold_);
        std::cout << "\n";
        std::cout << "Open Threshold: ";
        std::cout << static_cast<int>(emg_handopen_threshold);
        std::cout << "\n";
        std::cout << "Close Threshold: ";
        std::cout << static_cast<int>(emg_handclose_threshold);
        std::cout << "\n";
        std::cout << "Negative offset for Hold (decthr): ";
        std::cout << static_cast<int>(emg_threshold_decay_);
        std::cout << "\n";});

    _menu->add_item("emaskop", "measure emg for new open mask", [this](std::string){setEmgMaskOpen();});
    _menu->add_item("emaskcl", "measure emg for new close mask", [this](std::string){setEmgMaskClose();});

    _menu->add_item("emaskprint", "print current masks of emg", [this](std::string){
        std::cout << "MaskOpen: ";
        for (auto v : MaskOpen_) std::cout << static_cast<int>(v);
        std::cout << "\n";
        std::cout << "MaskClose: ";
        for (auto v : MaskClose_) std::cout << static_cast<int>(v);
        std::cout << "\n";});

    _menu->add_item("emaskres", "reset emg mask to default", [this](std::string){std::vector<int8_t> MaskOpen_  = {1, 1, 1, 0, 0, 0, 0, 0}; MaskClose_ = {0, 0, 0, 0, 1, 1, 1, 0};});
    
    // in order to set new close mask: enter emaskcl XXXXXXXX  (XXX... sequecen being 0/1), if not 8 digits: new calibration
    _menu->add_item("emaskrescl", "set new close mask", [this](std::string arg){
        if (arg.size() != 8) {
            std::cerr << "Expected exactly 8 digits (e.g. 11100000)\n";
            setEmgMaskClose(); // in order to calibrate: call menu item with invalid argument
            return;
        }

        MaskClose_.clear();
        for (char c : arg) {
            if (c == '0' || c == '1')
                MaskClose_.push_back(static_cast<int8_t>(c - '0'));
            else {
                std::cerr << "Invalid character in mask (must be 0 or 1)\n";
                return;
            }
        }

        std::cout << "Mask updated: ";
        for (auto v : MaskClose_) std::cout << static_cast<int>(v);
        std::cout << "\n";
    });

    _menu->add_item("emaskresop", "set new open mask",  [this](std::string arg) {
        if (arg.size() != 8) {
            std::cerr << "Expected exactly 8 digits (e.g. 11100000)\n";
            setEmgMaskOpen(); // in order to calibrate: call menu item with invalid argument
            return;
        }

        MaskOpen_.clear();
        for (char c : arg) {
            if (c == '0' || c == '1')
                MaskOpen_.push_back(static_cast<int8_t>(c - '0'));
            else {
                std::cerr << "Invalid character in mask (must be 0 or 1)\n";
                return;
            }
        }

        std::cout << "Mask updated: ";
        for (auto v : MaskOpen_) std::cout << static_cast<int>(v);
        std::cout << "\n";
    });


    // to do!
    // menu items for calibration during loop:
    // reset all thresholds to standard values
    // reset all thresholds to extreme values to successively adjust and raise / lower them:
    // open/close, then cocontr, then lower bound for hold- cmd
    // print current thresholds

    //for (int i = 0; i < c_nElectrodes; i++) {
    //    emgs_rms_[i] = 0;
    //}
    // this causes a crash during startup
}

// menu: 

CEAC_elb_switch::~CEAC_elb_switch()
{
    stop_and_join();
}

// maybe move to utils/myoband library?
void CEAC_elb_switch::setEmgMaskOpen()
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

void CEAC_elb_switch::setEmgMaskClose()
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
    
    
    // maybe move these two linis to constructor? would require a double check respective comands in menu
    original_cutoffFrequencyElbow_ = lawVive_.getCutoffFrequencyElbow();
    original_controlGainElbow_ = lawVive_.getElbowGain();

    std::cout << "Reference positions initialized successfully" << std::endl;
    euler_ref_CEAC_arm_[0] = euler_arm_[0];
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
/*
void CEAC_elb_switch::emgCalib()
{
    //-> integrate into loop!
    // Find 3 electrodes with highest signal for open and close respectively
    // press enter to register open
    // 3-2-1 go
    // measure for one sec

    // press enter to register close
    // 3-2-1 go
    // measure for one sec


    // Measure average signal for open/close motion (all 6 electrodes)
    // press enter 


    // test part: start with global factor = 0.5
    // make movement "close" raise factor by .05 every time, until hand actually closes -> add .1 factor and save thresh
    // make movement "open" lower factor by .05 every time, until hand actually opens -> add .1 factor and save thresh
    // make <short> co-contraction and raise factor till signal is registered

    // prolonged co-contraction:
    // hold contraction for 5 sec in uncomfortable position - lower lower bond until <hold> is recognized


}
*/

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
    emgs_rms_ = robot_-> sensors.myoband->get_emgs_rms();

    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgs_rms_[i];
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
            emgs_rms_[i] = emgFilt[i];
        }
    }

    // emgs_rms_ is filtered from now on:
    int emg_handopen  = std::inner_product(MaskOpen_.begin(), MaskOpen_.end(), emgs_rms_.begin(), 0);
    int emg_handclose = std::inner_product(MaskClose_.begin(), MaskClose_.end(), emgs_rms_.begin(), 0);
    int emg_sum = emg_handopen + emg_handclose;

    if (print_emg_sum_==1) {printf("EMG sum filtered: %i \n",emg_sum);}
    // 2 EMG signals are extracted from all 8 electrodes of the Myo Band: Channel A (inside move), Channel B (outside move), Overall Sum
    // only do processEMG if emg_handopen and emg_handclose is more/less symmetrical, otherwise: intended signal might be open/close but hand too strong
    processEMG(emg_sum);

    ///////////////////////////////////////////////////////////////////////////
    // elbow control
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);
    lawVive_.setNG_IMUData(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    
    // ?CheckLimitElbow();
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
    
    robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);

    ///////////////////////////////////////////////////////////////////////////
    // wrist control (using wrist quad)

    double quat_arm[4];

    // get Quat
    //robot_->sensors.bnoImu->getEuler(euler_arm_); // doesn't work well (or should I say: "at all"?)
    robot_->sensors.bnoImu->getQuat(quat_arm);
    //printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);

    // move quat to euler conversion to utils?

    // normalized? -> yes!
    //printf("Quadratic Sum of quat: %.3f\n", (quat[0]*quat[0] + quat[1]*quat[1] + quat[2]*quat[2] + quat[3]*quat[3]));

    // roll (x-axis rotation) this is the one we're interested in for wrist rotation
    double sinr_cosp = 2 * (quat_arm[0] * quat_arm[1] + quat_arm[2] * quat_arm[3]);
    double cosr_cosp = 1 - 2 * (quat_arm[1] * quat_arm[1] + quat_arm[2] * quat_arm[2]);
    euler_arm_[0] = 180 / M_PI * std::atan2(sinr_cosp, cosr_cosp); // including trafo to angle in degrees

    // pitch (y-axis rotation)
    double sinp = std::sqrt(1 + 2 * (quat_arm[0] * quat_arm[2] - quat_arm[1] * quat_arm[3]));
    double cosp = std::sqrt(1 - 2 * (quat_arm[0] * quat_arm[2] - quat_arm[1] * quat_arm[3]));
    euler_arm_[1] = 180 / M_PI * 2 * (std::atan2(sinp, cosp) - M_PI / 2);

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (quat_arm[0] * quat_arm[3] + quat_arm[1] * quat_arm[2]);
    double cosy_cosp = 1 - 2 * (quat_arm[2] * quat_arm[2] + quat_arm[3] * quat_arm[3]);
    euler_arm_[2] =  180 / M_PI * std::atan2(siny_cosp, cosy_cosp);


    printf("Euler Angles: %.2f\t%.2f\t%.2f\n;     Quat Angles: %.2f\t%.2f\t%.2f\t%.2f\n", euler_arm_[0], euler_arm_[1],euler_arm_[2],      quat_arm[0], quat_arm[1],quat_arm[2], quat_arm[3]);  

    switch(wrist_mode_) {
        case wrist_mode_CEAC:
            // CEAC mode: Control wrist based on hand orientation relative to reference
            
            // Apply deadzone to prevent jitter around reference position
            // Wrist velocity from hand IMU
            LowPassFilter(cutoffFrequencyWrist_, euler_arm_[0], euler_ref_CEAC_arm_[0]);
            if (std::abs(euler_arm_[0] - euler_ref_CEAC_arm_[2]) > deadzoneWristRot_) {
                // Calculate velocity with deadzone compensation
                wrist_vel_ = - p_prono_CEAC_ * ((euler_arm_[0] - euler_ref_CEAC_arm_[0]) + 
                        copysign(deadzoneWristRot_, euler_arm_[0] - euler_ref_CEAC_arm_[0])); // + ... - ...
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
            //printf("torso side bend: %.2f, hand rot: %.2f, wrist vel1: %.2f, wrist vel2: %.2f, wrist vel cmobined: %.2f\n",euler_torso_[1],euler_arm_[0], wrist_vel_,wrist_vel_torso_,wrist_vel_combined_);
            //printf("BNO z rot: %.2f, CEAC reference: %.2f, wirst velocity command: %.2f\n",euler_hand_[2],euler_ref_CEAC_hand_[2],wrist_vel_);
            break;

        case wrist_mode_STAB:
            // Stabilization mode: Compensate for hand rotation to maintain wrist position
            wrist_vel_ = - p_prono_stab_ * (robot_->joints.wrist_pronation->pos() + (-euler_arm_[0]-euler_ref_STAB_arm_[0])); // - (+... +(-))
            // Apply stabilization velocity commands
            if(wrist_vel_>0) robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_));
            else robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
            //printf("Wrist vel: %.2f\n",wrist_vel_);
            //printf("BNO z rot: %.2f, stabilizing reference: %.2f, wirst velocity command: %.2f\n",euler_arm_[0],euler_ref_STAB_arm_[2],wrist_vel_);
            break;
    }

    

    ///////////////////////////////////////////////////////////////////////////
    // adjust weights later for more accurate control
    // hand control

    if (emg_sum <emg_threshold_)
    {
        if (emg_handclose > emg_handclose_threshold && emg_handclose > 2*emg_handopen)
        {
            above_threshold_counter_handclose_++;
            // Prevent simultaneous hand gestures
            above_threshold_counter_handopen_ = std::max(0, above_threshold_counter_handopen_ - 1);
            // Execute hand close if threshold reached
            if (above_threshold_counter_handclose_ >= threshold_cycles_handclose_/2) {
                printf("Gesture <In> detected. Close rsl steeper hand.\n");
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
                hand_mode_ = hand_mode_CLOSE;
                above_threshold_counter_handclose_ = 0; // maybe do not reset or reset to emg_handopen_threshold_/2 etc
            }
        } else {
            // Decay hand close counter more gradually
            above_threshold_counter_handclose_ -= 1; //0.5;
        }

        if (emg_handopen > emg_handopen_threshold && emg_handopen > 2*emg_handclose)
        {
            above_threshold_counter_handopen_++;
            // Prevent simultaneous hand gestures
            above_threshold_counter_handclose_ = std::max(0, above_threshold_counter_handclose_ - 1);
            
            // Execute hand open if threshold reached
            if (above_threshold_counter_handopen_ >= threshold_cycles_handopen_/2) {
                printf("Gesture <Out> detected. Open rsl steeper hand.\n");
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
                hand_mode_ = hand_mode_OPEN;
                above_threshold_counter_handopen_ = 0; // maybe do not reset or reset to emg_handopen_threshold_/2 etc
            }
        } else {
            // Decay hand open counter more gradually
            above_threshold_counter_handopen_ -= 0.5;
        }
    }
    
    else // reduce counter
    {
        above_threshold_counter_handclose_ = std::max(0, above_threshold_counter_handclose_ - 1);
        above_threshold_counter_handopen_ = std::max(0, above_threshold_counter_handopen_ - 1);
    }
    
    ///////////////////////////////////////////////////////////////////////////
    // lightshow / coded in a bit of a weird way as not all states are represented as states explicitely in code
    if (cocontr_state_ == cocontr_hold)
    {
        robot_->user_feedback.leds->set(LedStrip::purple, 10);
    }
    else if (cocontr_state_ == cocontr_short_hold)
    {
        robot_->user_feedback.leds->set(LedStrip::orange, 10);
    }
    else if (emg_sum >= emg_threshold_)
    {
        robot_->user_feedback.leds->set(LedStrip::red, 10);
    }   
    else if (emg_sum < emg_threshold_)
    {
        /*
        if (wrist_mode_ == wrist_mode_CEAC)
        {
            robot_->user_feedback.leds->set(LedStrip::green, 10);
        }
        else
        {
            robot_->user_feedback.leds->set(LedStrip::blue, 10);
        }
        */
       if (lawVive_.getElbowGain() > 0)
        {
            robot_->user_feedback.leds->set(LedStrip::green, 10);
        }
        else
        {
            robot_->user_feedback.leds->set(LedStrip::blue, 10);
        }
    }
    
    SendDataMqtt();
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
void CEAC_elb_switch::SendDataMqtt()
{   
    // conventions for MQTT messages (modes):
    // 1: CEAC
    // -1: CECC
    // -10: OFF
    // 5: CCC
    // 0: STAB

    // IMU Data ((quat)) assuming qw, qx, qy, qz order
    // get quats of torso
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);
    //_mqtt.publish("sam/imu_trunk_qw", std::to_string(euler_torso_[0]));
    _mqtt.publish("sam/imu_trunk_qx", std::to_string(euler_torso_[0]));
    _mqtt.publish("sam/imu_trunk_qy", std::to_string(euler_torso_[1]));
    _mqtt.publish("sam/imu_trunk_qz", std::to_string(euler_torso_[2]));
    // get quats of arm
    robot_->sensors.bnoImu->getEuler(euler_arm_);
    //_mqtt.publish("sam/imu_bno_qw", std::to_string(euler_arm_[0]));
    _mqtt.publish("sam/imu_bno_qx", std::to_string(euler_arm_[0]));
    _mqtt.publish("sam/imu_bno_qy", std::to_string(euler_arm_[1]));
    _mqtt.publish("sam/imu_bno_qz", std::to_string(euler_arm_[2]));

    // Myoband EMG Data
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms_[i]));
        //printf("sam/emg%i = %d \n", i, emgs_rms_[i]);
    }
    _mqtt.publish("sam/emg_sum", std::to_string(emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2] + emgs_rms_[3] + emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6] + emgs_rms_[7]));
    _mqtt.publish("sam/emg_thresh", std::to_string(emg_threshold_)); // emg threshold for cocontraction
    // myoband signals (hand open/close)
    switch (hand_mode_) {
        case hand_mode_OPEN:
            _mqtt.publish("sam/hand_mode", std::to_string(1));
            printf("sam/hand_mode = hand_open \n");
            break;
        case hand_mode_CLOSE:
            _mqtt.publish("sam/hand_mode", std::to_string(0));
            printf("sam/hand_mode = hand_close \n");
            break;
        case hand_mode_OFF:
            _mqtt.publish("sam/hand_mode", std::to_string(-10));
            printf("sam/hand_mode = hand_off \n");
            break;
    }

    // Elbow Data
    _mqtt.publish("sam/elbow_fc", std::to_string(lawVive_.getCutoffFrequencyElbow()));
    _mqtt.publish("sam/elbow_gain", std::to_string(lawVive_.getElbowGain()));

    printf("reference for elbow: %.2f\n", lawVive_.getRollReference());

    
    if (lawVive_.getCutoffFrequencyElbow() == 0) {
        _mqtt.publish("sam/elbow_mode", std::to_string(5));
        printf("sam/elbow_mode = CCC \n");
    } else if (lawVive_.getElbowGain() > 0) {
        _mqtt.publish("sam/elbow_mode", std::to_string(1));
        printf("sam/elbow_mode = CEAC \n");
    } else {
        _mqtt.publish("sam/elbow_mode", std::to_string(-1));
        printf("sam/elbow_mode = CECC \n");
    }
    
    _mqtt.publish("sam/elbow_ref", std::to_string(lawVive_.getRollReference())); // euler_ref_CEAC_arm_[1] is the reference angle for elbow CEAC
    
    printf("elbow_ref_x: %.2f\n", euler_ref_CEAC_torso_[0]);
    printf("getRoll(): %d \n", lawVive_.getRoll());
    printf("elbow_ref_y: %.2f\n", euler_ref_CEAC_torso_[1]);
    printf("elbow_ref_z: %.2f\n", euler_ref_CEAC_torso_[2]);
    

    _mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
    // elbow position from Optitrack so not here

    // Wrist Data
    switch (wrist_mode_){
        case wrist_mode_CEAC:
            _mqtt.publish("sam/wrist_mode", std::to_string(1));
            printf("sam/wrist_mode = wrist_ceac \n");
            break;
        case wrist_mode_STAB:
            _mqtt.publish("sam/wrist_mode", std::to_string(0));
            printf("sam/wrist_mode = wrist_stab \n");
            break;
        case wrist_mode_OFF:
            _mqtt.publish("sam/wrist_mode", std::to_string(-10));
            printf("sam/wrist_mode = wrist_off \n");
            break;
    }
    _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_)); // maybe change to wrist_vel_combined
    _mqtt.publish("sam/wrist_ang", std::to_string(robot_->joints.wrist_pronation->pos())); // angle of wrist
    _mqtt.publish("sam/wrist_ref_ceac", std::to_string(euler_ref_CEAC_arm_[0])); // euler_ref_CEAC_arm_[0] is the reference angle for wrist CEAC
    _mqtt.publish("sam/wrist_ref_stab", std::to_string(euler_ref_STAB_arm_[0])); // euler_ref_STAB_arm_[0] is the reference angle for wrist STAB
    // euler_ref_CEAC_torso_[1]?
}

// from Cybathlon.cpp, slight changes
void CEAC_elb_switch::processEMG(int current_EMG) // could I also use emg_sum here?
{    
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // including lightshow to indicate user what mode prosthesis is in.

    // Valid duration ranges for contraction and release phases
    // probably required a factor 2 (as added) to adjust from 0.04 to 0.02 seconds loop time
    const int contractMinDuration = 60/40; //2* 60/40; // 2* 80 / 40;   // 50 / 25
    const int contractMaxDuration =  10; //20;//2* 240 / 40;  // 200 / 25
    const int releaseMinDuration = 60/40;//2* 60/40; // 2* 80 / 40;    // 50 / 25
    const int releaseMaxDuration = 320/40; // 2* 320 / 40;   // 200 / 25
    // Current state in state machine detecting multiple contractions
    // static int cocontr_state_ = cocontr_idle;
    static int currStateDuration = 0;  // Duration of current state


    // CONTRACTION STATE MACHINE
    // state machine logic (highest level) not state-based, but input-based

    // Sum of all EMG -> high-level control
    // Christophe: single contraction would be less energy consuming

    // 3 parameters can be changed: cutoff freqeuncy, sign of gain, magnitude of gain

    ///// new code for hand control:
    // first state, then input signal
    switch (cocontr_state_)
    {

    case cocontr_idle:
        lawVive_.setElbowCutoffFrequency(original_cutoffFrequencyElbow_); // in case it was set before.
        if (current_EMG < emg_threshold_)
        {
            currStateDuration++; // stay idle
        }
        else if (current_EMG >= emg_threshold_)
        {
            cocontr_state_ = cocontr_first_high; // Start first contraction
            printf("state switch: cocontr_idle -> cocontr_first_high\n\n");
            currStateDuration = 0;
        }
        break;

    case cocontr_first_high:
        if (current_EMG < emg_threshold_)
        {
            if (currStateDuration < contractMinDuration) // Contraction was too short
            {
                cocontr_state_ = cocontr_idle; // Go back to neutral state
                currStateDuration = 0;
                printf("state switch: cocontr_first_high -> cocontr_idle, contraction too short\n\n");
            }
            else if (currStateDuration >= contractMinDuration)
            {
                cocontr_state_ = cocontr_low_again; // Start first release
                currStateDuration = 0;
                printf("state switch: cocontr_first_high -> cocontr_low_again\n\n");
            }
        }
        else if (current_EMG >= emg_threshold_)
        {
           //if (currStateDuration >= contractMinDuration/4)
            //{
            //    robot_->user_feedback.leds->set(LedStrip::red, 10* std::min(1,currStateDuration / contractMinDuration));
            //}
            if (currStateDuration > contractMaxDuration) // Contraction is too long for short signal
            {
                cocontr_state_ = cocontr_hold; // Go to "held contraction" state
                currStateDuration = 0;
                printf("state switch: cocontr_first_high -> cocontr_hold\n\n");
                printf("----\ncocontr_hold detected\n\n");
                emg_threshold_ -= emg_threshold_decay_; // make sure that holding is easier for user
                lawVive_.setElbowCutoffFrequency(0); // turn control into CCC
                 
                robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            }
            else if (currStateDuration <= contractMaxDuration)
            {
                currStateDuration++;
            }
        }
        break;

    case cocontr_hold:
        if (current_EMG < emg_threshold_)
        {
            // Go back to neutral state, reset all necessary parameters
            cocontr_state_ = cocontr_idle;
            currStateDuration = 0;
            printf("state switch: cocontr_hold -> cocontr_idle\n\n");
            printf("----\ndetected: cocontr_hold released\n\n");
            emg_threshold_ = original_emg_threshold_;
            lawVive_.setElbowCutoffFrequency(original_cutoffFrequencyElbow_);
            // you could furthermore update the reference position of the elbow joint to immediately stop movement
            // see setinitialrollreference() in lawvive.cpp (not yet implemented)
            // no update of reference position here is totally fine in practice, as CCC for small movements
            // and even leading to a smother movement when stopping

        }
        else if (current_EMG >= emg_threshold_)
        {
            printf("no state switch, keep holding tight\n\n");
            // you could also set fc to zero here again every loop cycle
            // 50 = lower limit, 0.93 = decay factor
            emg_threshold_= (emg_threshold_-35)* 0.93 + 35; 
            currStateDuration++;
        }
        break;

    case cocontr_low_again:
        if (current_EMG < emg_threshold_)
        {
            if (currStateDuration > releaseMaxDuration)
            {                                  // Release is long enough not to expect short-short
                cocontr_state_ = cocontr_idle; // Go back to neutral state
                currStateDuration = 0;
                printf("state switch: cocontr_low_again -> cocontr_idle\n\n");
                printf("----\ndetected: cocontr short\n\n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                if (wrist_mode_==wrist_mode_CEAC)
                {
                    // Reset wrist encoder position for stabilization mode
                    wrist_mode_ = wrist_mode_STAB;
                    robot_->joints.wrist_pronation->set_encoder_position(0);
                    euler_ref_STAB_arm_[0] = -euler_arm_[0]; // opposite sign here compare to other code due to euler angles
                }
                else if (wrist_mode_==wrist_mode_STAB)
                {
                    // Set reference orientation for CEAC mode
                    wrist_mode_ = wrist_mode_CEAC; // in reference file: first mode switch, then update of ref values
                    euler_ref_CEAC_arm_[0] = euler_arm_[0];
                }
                // lawVive_.setElbowControlGain(-lawVive_.getElbowGain()); // switch wrist: stab <-> CEAC 
            }
            else if (currStateDuration <= releaseMaxDuration)
            {
                currStateDuration++;
            }
        }
        else if (current_EMG >= emg_threshold_)
        {
            if (currStateDuration > releaseMinDuration)
            {
                cocontr_state_ = cocontr_second_high; // We have spent enough time in the low to let us be lifted up by a high EMG signal.
                printf("state switch: cocontr_low_again -> cocontr_second_high\n\n");
                currStateDuration = 0;
            }
            else // confusion, noisy signal
            {
                cocontr_state_ = cocontr_idle; // maybe go back to first_high?!
                currStateDuration = 0;
            }
        }
        break;

    case cocontr_second_high:
        if (current_EMG < emg_threshold_)
        {
            if (currStateDuration < contractMinDuration) // Contraction was too shortconfusion, noisy signal?! ie duration of second_high
            {
                cocontr_state_ = cocontr_idle;           // Go back to neutral state?! Maybe go back to low_again?
                printf("state switch: cocontr_second_high -> cocontr_idle\n\n");
                currStateDuration = 0;
            }
            else if (currStateDuration >= contractMinDuration) 
            {
                cocontr_state_ = cocontr_again_low_again;
                currStateDuration = 0; // Start second release
                printf("state switch: cocontr_second_high -> cocontr_again_low_again\n\n");
                printf("----\ndetected: cocontr short-short\n\n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                lawVive_.setElbowControlGain(-lawVive_.getElbowGain()); // switch to CECC <-> CEAC
                // CECC with adjusted gain that actually maintains EEF position
            }
        }
        else if (current_EMG >= emg_threshold_)
        {
            if (currStateDuration > contractMaxDuration) // Contraction is too long for short-short
            {
                cocontr_state_ = cocontr_short_hold;
                currStateDuration = 0;
                printf("state switch: cocontr_second_high -> cocontr_short_hold\n\n");
                printf("----\ndetected: cocontr_short_hold\n\n");
                emg_threshold_ -= emg_threshold_decay_; // make sure that holding is easier for user
                robot_->user_feedback.buzzer->makeNoise(Buzzer::QUADRUPLE_BUZZ);
                lawVive_.setElbowControlGain(-lawVive_.getElbowGain()); // switch to CECC (invert gain)
            }
            else if (currStateDuration <= contractMaxDuration)
            {
                currStateDuration++; // Increase current contraction duration
            }
        }
        break;

    case cocontr_short_hold:
        if (current_EMG < emg_threshold_) // cocontr short-hold isch over
        {
            cocontr_state_ = cocontr_idle; // Go back to neutral state
            currStateDuration = 0;
            printf("state switch: cocontr_short_hold -> cocontr_idle\n\n");
            printf("----\ndetected: cocontr_short_hold released\n\n");
            emg_threshold_ = original_emg_threshold_;
            lawVive_.setElbowControlGain(-lawVive_.getElbowGain()); // revert sign of CEAC again
            lawVive_.setElbowCutoffFrequency(1000); // set current pos as reference 
        }
        else if (current_EMG >= emg_threshold_)
        {
            printf("no state switch, keep holding tight\n\n");
            // 50 = lower limit, 0.95 = decay factor
            emg_threshold_= (emg_threshold_-35)* 0.93 + 35; 
            currStateDuration++; // Increase current contraction duration
        }
        break;

    case cocontr_again_low_again:
        if (current_EMG < emg_threshold_)
        {
            if (currStateDuration > releaseMinDuration)
            {
                cocontr_state_ = cocontr_idle;
                currStateDuration = 0;
            }
            else
            {
                currStateDuration++;
            }
        }
        else if (current_EMG >= emg_threshold_) // stay where we are to avoid triggering another single short contraction
        {
            if (currStateDuration > releaseMinDuration) // maybe go back to second_high?! // could be relevant in case of triple contraction
            {
                currStateDuration++;
            }
            else if (currStateDuration <= releaseMinDuration)
            cocontr_state_ = cocontr_idle; 
            currStateDuration = 0;
        }
        break;

    default:
        cocontr_state_ = cocontr_idle;
        currStateDuration = 0;
        emg_threshold_ = original_emg_threshold_;
        break;
    }
}