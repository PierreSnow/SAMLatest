#include "testMYO.h"
#include "utils/check_ptr.h"
#include "control/algo/lawvive.h"

// for wait function
#include <thread>
#include <chrono>

TestMYO::TestMYO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test MYO", 0.02) // 0.02 changed to ... number is loop time in seconds
    , robot_(robot)
{
    /*
    if (!check_ptr(robot_->sensors.myoband)) { // only works with included check_ptr.h
        printf("At least I can print this!\n");
        throw std::runtime_error("Test MYO is missing components");
        printf("Hey fellas I can still print!\n");
    }
    */
    if (robot_->sensors.myoband == nullptr) {
        printf("At least I can print this!\n");
        throw std::runtime_error("Test MYO is missing components");
        printf("Hey fellas I can still print!\n");
    }

    _menu->set_code("testmyo");
    _menu->set_description("Test MYO Band");
    _menu->add_item("p1", "Set pronation Gain CEAC", [this](std::string arg) { p_prono_CEAC= std::stoi(arg); });
    _menu->add_item("p2", "Set pronation Gain Stabilizer", [this](std::string arg) { p_prono_stab = std::stoi(arg); });
    _menu->add_item("dead", "Set pronation deadzon wrist rot CEAC", [this](std::string arg) { deadzoneWristRot = std::stoi(arg); });
    _menu->add_item("fc", "Set cutoff frequency rot CEAC", [this](std::string arg) { cutoffFrequencyWrist_ = std::stoi(arg); });
    _menu->add_item("threshcount", "Set number of cycles above threshold to switch", [this](std::string arg) { threshold_cycles_mode_ = std::stoi(arg); });
    _menu->add_item("vib", "vibration", [this](std::string arg){robot_->sensors.myoband->vibrate_short();});

}

TestMYO::~TestMYO()
{
    stop_and_join();
}

bool TestMYO::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    startTime_ = clock::now();
    robot_->sensors.bnoImu->getEuler(euler_ref_CEAC);
    euler_ref_stab[0] = euler_ref_CEAC[0];
    euler_ref_stab[1] = euler_ref_CEAC[1];
    euler_ref_stab[2] = euler_ref_CEAC[2];
    return true;
}

void TestMYO::cleanup()
{
    printf("Position according to encoder: %.2f\t\n", robot_->joints.wrist_pronation->pos());
    robot_->joints.wrist_pronation->forward(0); // stop the motor
}

void TestMYO::LowPassFilter(double cutoffFrequency, double input, double& output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    double dt = 0.02; // exec_time_ * 1e-6;  // Convert microseconds to seconds if necessary
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency);  // Time constant
    const double alpha = dt / (tau + dt);
    output = alpha * input + (1.0 - alpha) * output;
}

void TestMYO::loop(double dt, clock::time_point time)
{
    double quat[4];
    double euler[3];

    robot_->sensors.bnoImu->getEuler(euler);
    //printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);

    // move quat to euler conversion to utils?

    // normalized? -> yes!
    //printf("Quadratic Sum of quat: %.3f\n", (quat[0]*quat[0] + quat[1]*quat[1] + quat[2]*quat[2] + quat[3]*quat[3]));

    // roll (x-axis rotation)
    // double sinr_cosp = 2 * (quat[0] * quat[1] + quat[2] * quat[3]);
    // double cosr_cosp = 1 - 2 * (quat[1] * quat[1] + quat[2] * quat[2]);
    // euler[0] = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    // double sinp = std::sqrt(1 + 2 * (quat[0] * quat[2] - quat[1] * quat[3]));
    // double cosp = std::sqrt(1 - 2 * (quat[0] * quat[2] - quat[1] * quat[3]));
    // euler[1] = 2 * std::atan2(sinp, cosp) - M_PI / 2;

    // yaw (z-axis rotation)
    // double siny_cosp = 2 * (quat[0] * quat[3] + quat[1] * quat[2]);
    // double cosy_cosp = 1 - 2 * (quat[2] * quat[2] + quat[3] * quat[3]);
    // euler[2] = std::atan2(siny_cosp, cosy_cosp);



//printf("Euler Angles: %.2f\t%.2f\t%.2f\n", euler[0], euler[1],euler[2]);   


    // actuate motors:
    // forward backward statt set velocity
    // pos() nur einmal pro loop aufrufen

    


    //double quat[4];
    //robot_->sensors.myoImu->getQuat(quat);
    //printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);



    if (robot_-> sensors.myoband) {  
        if (!robot_-> sensors.myoband->connected()) {
            // Optionally, try to reconnect (if setup() is public)
            // robot_->Myoband->setup(); // Only if setup() is public and safe to call
            printf("Myoband not connected!\n");
            return;
        }

        std::vector<int8_t> emgs = robot_-> sensors.myoband->get_emgs();
        std::vector<int32_t> emgs_rms = robot_-> sensors.myoband->get_emgs_rms();

        int emg_sum = emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
        int emg_threshold = 130;
        
        int emg_handopen =emgs_rms[0] + emgs_rms[1] + emgs_rms[7];
        int emg_handopen_threshold = 40;

        int emg_handclose = emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7];
        int emg_handclose_threshold = 40;

        printf("Euler_ref_CEAC = %.2f \n", euler_ref_CEAC[2]);
        printf("Euler_ref_stab = %.2f \n", euler_ref_stab[2]);
        printf("Euler = %.2f \n", euler[2]);
        printf("above_threshold_counter_mode_ = %.2i \n", above_threshold_counter_mode_);
        
        if (above_threshold_counter_mode_ < 0) {above_threshold_counter_mode_=0;}

        if (emg_sum > emg_threshold) {
            above_threshold_counter_mode_++;
            above_threshold_counter_handclose_ = above_threshold_counter_handclose_-1;
            above_threshold_counter_handopen_ = above_threshold_counter_handopen_-1;
            if (above_threshold_counter_mode_ >= threshold_cycles_mode_) {
                // Switch mode after enough cycles above threshold
                if (mode_ == Mode_CEAC) {
                    mode_ = Mode_stab;
                    printf("Switched to Stabilization Mode\n\n");
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ);
                    //if (robot_->user_feedback.leds) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
                    euler_ref_stab[2] = euler[2];
                    robot_->joints.wrist_pronation->set_encoder_position(0); // update new target position
                } else {
                    mode_ = Mode_CEAC;
                    printf("Switched to CEAC Mode\n\n");
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                    //if (robot_->user_feedback.leds) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
                    euler_ref_CEAC[2] = euler[2];
                }
                above_threshold_counter_mode_ = 0; //-threshold_cycles_; // Reset counter to negative value so that it takes extra time to switch again to avoid double switching
            }
        }
        else {// if emg_sum < emg_threshold
            above_threshold_counter_mode_--;
            
            // only if no strong co-contraction: check for hand close/open
            if (above_threshold_counter_handclose_ < 0) {above_threshold_counter_handclose_=0;}
            if (emg_handclose > emg_handclose_threshold){
                above_threshold_counter_handclose_++;
                above_threshold_counter_handopen_--;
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

            if (above_threshold_counter_handopen_ < 0) {above_threshold_counter_handopen_=0;}
            if (emg_handopen > emg_handopen_threshold){
                above_threshold_counter_handopen_++;
                above_threshold_counter_handclose_--;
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

        if (mode_ == Mode_CEAC) {
            LowPassFilter(cutoffFrequencyWrist_, euler[2], euler_ref_CEAC[2]);
            if (std::abs(euler[2]-euler_ref_CEAC[2]) > deadzoneWristRot) {
                wristRotVelocity_= p_prono_CEAC*((euler[2]-euler_ref_CEAC[2])-copysign(deadzoneWristRot,euler[2]-euler_ref_CEAC[2]));
                if (wristRotVelocity_>0) robot_->joints.wrist_pronation->forward(wristRotVelocity_);
                else robot_->joints.wrist_pronation->backward(-wristRotVelocity_);
                //printf("wristRotVelocity = %.2f\t \n", wristRotVelocity_);
            }
            else {
            robot_->joints.wrist_pronation->backward(0);
            //printf("wristRotVelocity = %.2f\t \n", wristRotVelocity_);
            }
        }
        else { // ie Mode_stab
            wristRotVelocity_= -p_prono_stab*((robot_->joints.wrist_pronation->pos())+(euler[2])); 
            if (wristRotVelocity_>0) robot_->joints.wrist_pronation->forward(wristRotVelocity_);
            else robot_->joints.wrist_pronation->backward(-wristRotVelocity_);
        }

        // lightshow:
        
        if (robot_->user_feedback.leds) {
            if (above_threshold_counter_mode_ >= threshold_cycles_mode_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_mode_/threshold_cycles_mode_);} //10);}
            // set(LedStrip::red, 10* threshold_counter_mode_/threshold_cycles_mode_);}
            else if (above_threshold_counter_handopen_ >= threshold_cycles_handopen_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_handclose_/threshold_cycles_handclose_);} //10* above_threshold_counter_handopen_/threshold_cycles_handopen_);} //10);}
            else (above_threshold_counter_handclose_ >= threshold_cycles_handclose_/4) {robot_->user_feedback.leds->set(LedStrip::red, 10* above_threshold_counter_handclose_/threshold_cycles_handclose_);} //10);}
            
            // same thing for ceac and stab switch
            else if (mode_ == Mode_CEAC) {robot_->user_feedback.leds->set(LedStrip::blue, 10);}
            else if (mode_ == Mode_stab) {robot_->user_feedback.leds->set(LedStrip::green, 10);}
        }

        
        /*
        else if (40 < emgs_rms[0] + emgs_rms[1] + emgs_rms[7]) {
            printf("Gesture <Out> detected. Open rsl steeper hand. \n");
            //robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::blue, 10); // 10 = number of LEDs
            }
        }
        
        else if (40 < emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7]) {
            printf("Gesture <In> detected. Close rsl steeper hand. \n");
            //robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::green, 10); // 10 = number of LEDs
            }
        }*/
       /*
        else {
            ///*
            printf("No gesture detected. \n");

            // stabilize:
           
            //printf("wristRotVelocity = %.2f\t \n", wristRotVelocity_);
    
            //robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); 

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::white, 10); // 10 = number of LEDs
            }//
                
        }
        */

    } else {
        printf("Myoband instance not available!\n");
    } 
}


/*
        robot_->sensors.myoband->vibrate_short();
        // throws error:
        // > terminate called after throwing an instance of 'std::length_error'
        // what():  cannot create std::vector larger than max_size()
        // Aborted

        printf("Vibrating short \n");


        Eigen::Quaternionf imu = robot_->sensors.myoband->get_imu();
        //printf("IMU quaternion: w=%.4f, x=%.4f, y=%.4f, z=%.4f\n", imu.w(), imu.x(), imu.y(), imu.z());

        Eigen::Vector3f acc = robot_->sensors.myoband->get_acc();
        //printf("ACC: x=%.4f, y=%.4f, z=%.4f\n", acc.x(), acc.y(), acc.z());

        Eigen::Vector3f gyro = robot_->sensors.myoband->get_gyro();
        //printf("GYRO: x=%.4f, y=%.4f, z=%.4f\n", gyro.x(), gyro.y(), gyro.z());
        
        if (130 < emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7]) {
            //robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            printf("Stroooooong muscles detected. I just buzzed. \n");

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::red, 10); // 10 = number of LEDs
            }
        }
        else if (40 < emgs_rms[0] + emgs_rms[1] + emgs_rms[7]) {
            printf("Gesture <Out> detected. \n");

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::blue, 10); // 10 = number of LEDs
            }
        }
        else if (40 < emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7]) {
            printf("Gesture <In> detected. \n");

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::green, 10); // 10 = number of LEDs
            }
        }
        else {
            printf("No gesture detected. \n");

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::white, 10); // 10 = number of LEDs
            }
        }

        

        // // lets try to vibrate the myoband
        // if (robot_->sensors.myoband->connected() && robot_->sensors.myoband != nullptr) {
        //     robot_->sensors.myoband->vibrate_short();
        //     //printf("I would have vibrated if I could. <sad Emoji>\n");
        // } else {
        //     printf("Myoband not connected, cannot vibrate.\n");
        // }

        //std::this_thread::sleep_for(std::chrono::milliseconds(5000));

*/
