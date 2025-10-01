#include "wk_remote_2dof.h"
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

wk_remote_2dof::wk_remote_2dof(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("wk_remote_2dof.cpp", samplingPeriod), robot_(robot)
{
    // Initialize VIVE listener
    // checkVIVE_ = check_ptr(robot_->sensors.vive);
    // if(!checkVIVE_) throw std::runtime_error("VIVE Listener not working!");

    if (!check_ptr(robot_->sensors.bnoImu))
    {
        throw std::runtime_error("Test BNO is missing components");
    }

    // if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl)) || robot_->joints.elbow_flexion->address() == 0x83)
    // {
    //     throw std::runtime_error("EMG is missing components");
    // }
    int port = 45458; // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port))
    {
        critical() << "Failed to bind on port" << port;
    }

if (!socket_.available()) {
    printf("Socket not available\n");
    
}

    _menu->set_code("wkrem");
    _menu->set_description("Remote control mode for user study 2025");
    _menu->add_item("no", "Number of cycles to open", [this](std::string arg)
                    {double temp = std::stod(arg); threshold_cycles_handopen_=temp; });
    _menu->add_item("nc", "Number of cycles to close", [this](std::string arg)
                    {double temp = std::stod(arg); threshold_cycles_handclose_=temp; });
    _menu->add_item("to", "Threshold to open", [this](std::string arg)
                    {double temp = std::stod(arg); emg_handopen_threshold=temp; });
    _menu->add_item("tc", "Threshold to close", [this](std::string arg)
                    {double temp = std::stod(arg); emg_handclose_threshold=temp; });
    _menu->add_item("wa", "Wrist active?", [this](std::string arg)
                    {double temp = std::stod(arg); wrist_active_=temp; });
    _menu->add_item("ha", "Hand active?", [this](std::string arg)
                    {double temp = std::stod(arg); hand_active_=temp; });
    _menu->add_item("hmyo", "Hand controlled via Myoband?", [this](std::string arg)
                    {double temp = std::stod(arg); hand_myo_=temp; });
    _menu->add_item("print", "Print the current Parameters", [this](std::string arg)
                    {printf("Parameters:\n");
                     printf("  wrist_active_ = %d\n", wrist_active_);
                     printf("  hand_active_ = %d\n", hand_active_);
                     printf("  hand_myo_ = %d\n", hand_myo_);
                    });
}

wk_remote_2dof::~wk_remote_2dof()
{
    stop_and_join();
    socket_.close();
}

bool wk_remote_2dof::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    if (!robot_->joints.elbow_flexion->is_calibrated())
    {
        robot_->joints.elbow_flexion->calibrate();
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    }
    // robot_->sensors.vive->begin(5005);
    robot_->sensors.bnoImu->initDevice();
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    // robot_->sensors.torso_ngimu->cleanup();
    std::cout << "Setup and calibration done" << std::endl;

    // --- Robust Initialization Loop (copied from EMG.cpp) ---
    int init_attempts = 0;
    const int MAX_INIT_ATTEMPTS = 50;
    bool initialized = false;
    while (!initialized && init_attempts < MAX_INIT_ATTEMPTS)
    {
        // robot_->sensors.vive->update();
        // VIVE_data_t current_data = robot_->sensors.vive->get_last_data();
        // lawVive_.setViveData(current_data);
        robot_->sensors.torso_ngimu->get_euler(euler_ref_EMG_torso_);
        lawCEAC_.setNG_IMUData(euler_ref_EMG_torso_[0], euler_ref_EMG_torso_[1], euler_ref_EMG_torso_[2]);
        initialized = lawCEAC_.InitReferencePositions(); // 0 for Ng IMU, 1 for VIVE  // () for law ceac

        if (!initialized)
        {
            std::cout << "Failed to initialize VIVE or NG IMU reference positions (Attempt " << init_attempts + 1 << "/" << MAX_INIT_ATTEMPTS << "). Retrying..." << std::endl;
            // std::this_thread::sleep_for(std::chrono::milliseconds(100));
            init_attempts++;
        }
    }

    if (!initialized)
    {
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

void wk_remote_2dof::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void wk_remote_2dof::loop(double dt, clock::time_point time)
{
    //printf("loop start print \n");
    
    
    // robot_->sensors.vive->update();
    // auto data = robot_->sensors.vive->get_last_data();
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);
    lawCEAC_.setNG_IMUData(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
    // std::cout<<data<<std::endl;
    // lawVive_.setViveData(data);

    // Set elbow velocity
    // robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_);
    // Set wrist velocity
    // if(wrist_vel_>=0) robot_->joints.wrist_pronation->forward(wrist_vel_);
    // else robot_->joints.wrist_pronation->backward(wrist_vel_);
    // Sey LEDs
    // robot_->user_feedback.leds->set(Led_color_, 11);

    if (!hand_active_){hand_mode_ = hand_mode_OFF;}

    // WRIST CONTROL
    robot_->sensors.bnoImu->getEuler(euler_hand_);

    
    if (check_ptr(robot_->sensors.myoband) & hand_active_ & hand_myo_)
    {
        emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();

        int emg_sum = emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2] + emgs_rms_[3] + emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6] + emgs_rms_[7];
        int emg_threshold = 130;

        int emg_handopen = emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2];

        int emg_handclose = emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6];

        above_threshold_counter_mode_ = std::max(0, above_threshold_counter_mode_);

        // Hand close gesture detection
        if (emg_handclose > emg_handclose_threshold)
        {
            above_threshold_counter_handclose_++;
            // Prevent simultaneous hand gestures
            above_threshold_counter_handopen_ = std::max(0, above_threshold_counter_handopen_ - 1);
            // Execute hand close if threshold reached
            if (above_threshold_counter_handclose_ >= threshold_cycles_handclose_)
            {
                printf("Gesture <In> detected. Close rsl steeper hand.\n");
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
                hand_mode_ = hand_mode_CLOSE;
                above_threshold_counter_handclose_ = 0;
            }
        }
        else
        {
            // Decay hand close counter more gradually
            above_threshold_counter_handclose_ -= 0.5;
        }

        // Hand open gesture detection
        if (emg_handopen > emg_handopen_threshold)
        {
            above_threshold_counter_handopen_++;
            // Prevent simultaneous hand gestures
            above_threshold_counter_handclose_ = std::max(0, above_threshold_counter_handclose_ - 1);
            // Execute hand open if threshold reached
            if (above_threshold_counter_handopen_ >= threshold_cycles_handopen_)
            {
                printf("Gesture <Out> detected. Open rsl steeper hand.\n");
                robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
                hand_mode_ = hand_mode_OPEN;
                above_threshold_counter_handopen_ = 0;
            }
        }
        else
        {
            // Decay hand open counter more gradually
            above_threshold_counter_handopen_ -= 0.5;
        }
    }


    // Handle buttons:
    if (!socket_.available())
        printf("Socket not available, loop terminated.\n");
        return;

    std::vector<std::byte> buf = socket_.receive();
    if (buf.size() != 6)
        printf("buf.size != 6\n");
        return; // ignore anything else
    printf("Received: ");
    size_t elbow_extension = 0;
    size_t elbow_flexion = 1;
    size_t wrist_prono = 2;
    size_t wrist_supna = 3;
    size_t hand_open = 4;
    size_t hand_close = 5;

    printf("pre print command\n");

    if (static_cast<int>(buf[elbow_extension]) == 0)
    {
        std::cout << "Elbow extension" << std::endl;
        robot_->joints.elbow_flexion->set_velocity_safe(25);
        _mqtt.publish("sam/elbow_vel", std::to_string(25));
/*
        robot_->joints.wrist_pronation->set_velocity_safe(0);
        _mqtt.publish("sam/wrist_vel", std::to_string(0));
        */
    }
    else if (static_cast<int>(buf[elbow_flexion]) == 0)
    {
        std::cout << "Elbow flexion" << std::endl;
        robot_->joints.elbow_flexion->set_velocity_safe(-25);
        _mqtt.publish("sam/elbow_vel", std::to_string(-25));
        _mqtt.publish("sam/wrist_vel", std::to_string(0));
/*
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        
        */
    }
    else if (wrist_active_ & static_cast<int>(buf[wrist_prono]) == 0)
    {
        std::cout << "Wrist pronation" << std::endl;
        robot_->joints.wrist_pronation->forward(70);
        _mqtt.publish("sam/wrist_vel", std::to_string(70));
        printf("Wrist velocity: %f\n", 70.0);

        robot_->joints.elbow_flexion->set_velocity_safe(0);
        _mqtt.publish("sam/elbow_vel", std::to_string(0));
    }
    else if (wrist_active_ & static_cast<int>(buf[wrist_supna]) == 0)
    {
        std::cout << "Wrist supination" << std::endl;
        robot_->joints.wrist_pronation->backward(70);
        _mqtt.publish("sam/wrist_vel", std::to_string(-70));

        robot_->joints.elbow_flexion->set_velocity_safe(0);
        _mqtt.publish("sam/elbow_vel", std::to_string(0));
    }
    else if (hand_active_ & !hand_myo_ & static_cast<int>(buf[hand_open]) == 0)
    {
        std::cout << "Hand open" << std::endl;
        robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
        hand_mode_ = hand_mode_OPEN;
    }
    else if (hand_active_ & !hand_myo_ & static_cast<int>(buf[hand_close]) == 0)
    {
        std::cout << "Hand close" << std::endl;
        robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
        hand_mode_ = hand_mode_CLOSE;
    }
    else
    {
        std::cout << "No action" << std::endl;
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        robot_->joints.wrist_pronation->forward(0);
        _mqtt.publish("sam/elbow_vel", std::to_string(0));
        _mqtt.publish("sam/wrist_vel", std::to_string(0));
    }
    SendDataMqtt();
}

void wk_remote_2dof::SendDataMqtt()
{
    // conventions for MQTT messages (modes):
    // wrist/elbow:
    // 1: CEAC
    // -1: CECC/STAB
    // 0: OFF
    // 5: CCC

    // hand:
    // open: 1
    // close: -1
    // off: 0

    // IMU Data ((euler))
    robot_->sensors.torso_ngimu->get_euler(euler_torso_);
    //_mqtt.publish("sam/imu_trunk_qw", std::to_string(euler_torso_[0]));
    _mqtt.publish("sam/imu_trunk_qx", std::to_string(euler_torso_[0]));
    _mqtt.publish("sam/imu_trunk_qy", std::to_string(euler_torso_[1]));
    _mqtt.publish("sam/imu_trunk_qz", std::to_string(euler_torso_[2]));
    // get quats of arm
    // robot_->sensors.bnoImu->getEuler(euler_arm_);
    //_mqtt.publish("sam/imu_bno_qw", std::to_string(euler_arm_[0]));

    robot_->sensors.bnoImu->getEuler(euler_arm_);
    //_mqtt.publish("sam/imu_bno_qw", std::to_string(euler_arm_[0]));
    _mqtt.publish("sam/imu_bno_qx", std::to_string(euler_arm_[0]));
    _mqtt.publish("sam/imu_bno_qy", std::to_string(euler_arm_[1]));
    _mqtt.publish("sam/imu_bno_qz", std::to_string(euler_arm_[2]));

    // Myoband EMG Data
    if (check_ptr(robot_->sensors.myoband) & hand_active_ & hand_myo_)
    {
        for (int i = 0; i < 8; i++)
        {
            _mqtt.publish("sam/emg" + std::to_string(i), std::to_string(emgs_rms_[i]));
            // printf("sam/emg%i = %d \n", i, emgs_rms_[i]);
        }
        _mqtt.publish("sam/emg_sum", std::to_string(emgs_rms_[0] + emgs_rms_[1] + emgs_rms_[2] + emgs_rms_[3] + emgs_rms_[4] + emgs_rms_[5] + emgs_rms_[6] + emgs_rms_[7]));
    }

    // myoband signals (hand open/close)
    switch (hand_mode_)
    {
    case hand_mode_OPEN:
        _mqtt.publish("sam/hand_mode", std::to_string(1));
        //printf("sam/hand_mode = hand_open \n");
        break;
    case hand_mode_CLOSE:
        _mqtt.publish("sam/hand_mode", std::to_string(-1));
        //printf("sam/hand_mode = hand_close \n");
        break;
    case hand_mode_OFF:
        _mqtt.publish("sam/hand_mode", std::to_string(0));
        //printf("sam/hand_mode = hand_off \n");
        break;
    }

    //elbow vel already sent in loop //_mqtt.publish("sam/elbow_vel", std::to_string(elbow_vel_));
    // elbow position from Optitrack so not here

    // Wrist Data
    // wrist vel already sent in loop // _mqtt.publish("sam/wrist_vel", std::to_string(wrist_vel_));                            // maybe change to wrist_vel_combined
    _mqtt.publish("sam/wrist_ang", std::to_string(robot_->joints.wrist_pronation->pos())); // angle of wrist
    
    printf("wrist_pronation: %.2f:\n",robot_->joints.wrist_pronation->pos());
    // euler_ref_CEAC_torso_[1]?
}
