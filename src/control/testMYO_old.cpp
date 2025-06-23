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
    _menu->add_item("vib", "vibration", [this](std::string arg){robot_->sensors.myoband->vibrate_short();});

}

TestMYO::~TestMYO()
{
    stop_and_join();
}

bool TestMYO::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    x_ref = 0;
    startTime_ = clock::now();
    return true;
}

void TestMYO::cleanup()
{
    printf("Position according to encoder: %.2f\t\n", robot_->joints.wrist_pronation->pos());
    robot_->joints.wrist_pronation->set_velocity_safe(0); // stop the motor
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

    //robot_->sensors.bnoImu->getQuat(quat);
    printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);

    // move quat to euler conversion to utils?

    // normalized? -> yes!
    //printf("Quadratic Sum of quat: %.3f\n", (quat[0]*quat[0] + quat[1]*quat[1] + quat[2]*quat[2] + quat[3]*quat[3]));

    // roll (x-axis rotation)
    double sinr_cosp = 2 * (quat[0] * quat[1] + quat[2] * quat[3]);
    double cosr_cosp = 1 - 2 * (quat[1] * quat[1] + quat[2] * quat[2]);
    euler[0] = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = std::sqrt(1 + 2 * (quat[0] * quat[2] - quat[1] * quat[3]));
    double cosp = std::sqrt(1 - 2 * (quat[0] * quat[2] - quat[1] * quat[3]));
    euler[1] = 2 * std::atan2(sinp, cosp) - M_PI / 2;

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (quat[0] * quat[3] + quat[1] * quat[2]);
    double cosy_cosp = 1 - 2 * (quat[2] * quat[2] + quat[3] * quat[3]);
    euler[2] = std::atan2(siny_cosp, cosy_cosp);

    printf("Euler Angles: %.2f\t%.2f\t%.2f\n", euler[0], euler[1],euler[2]);   


    // actuate motors:

    // stabilize:
    wristRotVelocity_= -500*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831)); 
    robot_->joints.wrist_pronation->set_velocity_safe(wristRotVelocity_); 
    printf("wristRotVelocity = %.2f\t \n", wristRotVelocity_);

    // CCC: deadzone as angle
           

    //double quat[4];
    //robot_->sensors.myoImu->getQuat(quat);
    //printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);
    
    //robot_->sensors.myoband->vibrate_short();
    //printf("Vibrating short \n");
    
    /*
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    robot_->sensors.myoband->vibrate_medium();
    printf("Vibrating medium \n");
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    
    robot_->sensors.myoband->vibrate_long();
    printf("Vibrating long \n");
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    */
//////////////
        /*
        robot_->joints.wrist_pronation->set_velocity_safe(-500*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831))); 
            //std::stod(1*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831)))); 

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::white, 10);} // 10 = number of LEDs
        */

         // CEAC (test outside loop)
            //x_t = euler[0]/6.2831; // original CEAC
/*
            x_t = (360*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831))); // CEAC on stabilizing mode
            
            LowPassFilter(cutoffFrequencyWrist_, x_t, x_ref); // x_ref_ =-> vgl. robot_->joints.wrist_pronation->set_encoder_position(0);
            
            printf("x_t = %.2f\t   x_ref = %.2f\t", x_t, x_ref);

            epsilonWristRot = x_t - x_ref;
            

            if (std::abs(epsilonWristRot) > deadzoneWristRot) {
                wristRotVelocity_ = -(1200/360)* (epsilonWristRot - copysign(deadzoneWristRot, epsilonWristRot));
                printf("epsilonWristRot = %.2f\t", epsilonWristRot); // in range +-1
                printf("wristRotVelocity = %.2f\t", wristRotVelocity_); // in range +-35
                    //if(flex_limit_ || ext_limit_){Led_color_ = LedStrip::purple;}
                    //else {Led_color_= LedStrip::green;}
            }
            else {
                wristRotVelocity_ = 0;
                //Led_color_ = LedStrip::red;
            }
            robot_->joints.wrist_pronation->set_velocity_safe(wristRotVelocity_); 
*/          
    
// stabilize (without myo)


/*
    if (robot_-> sensors.myoband) {  
        if (!robot_-> sensors.myoband->connected()) {
            // Optionally, try to reconnect (if setup() is public)
            // robot_->Myoband->setup(); // Only if setup() is public and safe to call
            printf("Myoband not connected!\n");
            return;
        }

        /*
        std::vector<int8_t> emgs = robot_-> sensors.myoband->get_emgs();
        printf("EMG vector size: %zu\n", emgs.size());

        for (size_t i = 0; i < emgs.size(); ++i) {
            printf("%d\t", emgs[i]);
        }
        printf("\n");*/

        /*
        if (robot_->user_feedback.leds) {
            robot_->user_feedback.leds->set(LedStrip::blue, 10); // 10 = number of LEDs
        }

        std::vector<int32_t> emgs_rms = robot_-> sensors.myoband->get_emgs_rms();
        //printf("EMG_rms vector size: %zu\n", emgs_rms.size());

        for (size_t i = 0; i < emgs_rms.size(); ++i) {
            //printf("%d\t", emgs_rms[i]);
        }
        printf("\n");

        Eigen::Quaternionf imu = robot_->sensors.myoband->get_imu();
        //printf("IMU quaternion: w=%.4f, x=%.4f, y=%.4f, z=%.4f\n", imu.w(), imu.x(), imu.y(), imu.z());

        Eigen::Vector3f acc = robot_->sensors.myoband->get_acc();
        //printf("ACC: x=%.4f, y=%.4f, z=%.4f\n", acc.x(), acc.y(), acc.z());

        Eigen::Vector3f gyro = robot_->sensors.myoband->get_gyro();
        //printf("GYRO: x=%.4f, y=%.4f, z=%.4f\n", gyro.x(), gyro.y(), gyro.z());       


        if (130 < emgs_rms[0] + emgs_rms[1] + emgs_rms[2] + emgs_rms[3] + emgs_rms[4] + emgs_rms[5] + emgs_rms[6] + emgs_rms[7]) {
            //robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            printf("Stroooooooooong Muscles detected. \n");

            // P-control of wrist_pronation (CCC-like)
            // robot_->joints.wrist_pronation->set_velocity_safe(300*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831)));
      */      
            /*
            // CEAC
            LowPassFilter(cutoffFrequencyWrist_, x_t, x_ref); // x_ref_ =-> vgl. robot_->joints.wrist_pronation->set_encoder_position(0);
            
            epsilonWristRot = x_t - x_ref;
            deadzoneWristRot = 0; // deadzone for elbow control

            if (std::abs(epsilonWristRot) > deadzoneWristRot) {
                wristRotVelocity_ = 1 * (epsilonWristRot - copysign(deadzoneWristRot, epsilonWristRot));
                    
                    //if(flex_limit_ || ext_limit_){Led_color_ = LedStrip::purple;}
                    //else {Led_color_= LedStrip::green;}
            }
            else {
                wristRotVelocity_ = 0;
                //Led_color_ = LedStrip::red;
            }

            */

            ///////
            // CEAC for turning

            /*
            x_t = (360*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831))); // CEAC on stabilizing mode
            
            LowPassFilter(cutoffFrequencyWrist_, x_t, x_ref); // x_ref_ =-> vgl. robot_->joints.wrist_pronation->set_encoder_position(0);
            
            printf("x_t = %.2f\t   x_ref = %.2f\t", x_t, x_ref);

            epsilonWristRot = x_t - x_ref;
            

            if (std::abs(epsilonWristRot) > deadzoneWristRot) {
                wristRotVelocity_ = (1200/360)* (epsilonWristRot - copysign(deadzoneWristRot, epsilonWristRot));
                printf("epsilonWristRot = %.2f\t", epsilonWristRot); // in range +-1
                printf("wristRotVelocity = %.2f\t", wristRotVelocity_); // in range +-35
                    //if(flex_limit_ || ext_limit_){Led_color_ = LedStrip::purple;}
                    //else {Led_color_= LedStrip::green;}
            }
            else {
                wristRotVelocity_ = 0;
                //Led_color_ = LedStrip::red;
            }
            robot_->joints.wrist_pronation->set_velocity_safe(wristRotVelocity_); 

            //////////////

            // use strong myo input to switch to CCC of wrist_pronation (but without opening/closing hand!)
            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::red, 10); // 10 = number of LEDs
            }
        }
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
        }
        else {
            ///*
            printf("No gesture detected. \n");

            //robot_->joints.hand_rsl->makeContraction(RSLHand::STOP);
            // start control loop
            wristRotVelocity_= -500*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831)); 
            robot_->joints.wrist_pronation->set_velocity_safe(wristRotVelocity_); 
            printf("wristRotVelocity = %.2f\t \n", wristRotVelocity_);
            //std::stod(1*(((robot_->joints.wrist_pronation->pos())/360)-(euler[0]/6.2831)))); 

            if (robot_->user_feedback.leds) {
                robot_->user_feedback.leds->set(LedStrip::white, 10); // 10 = number of LEDs
            }//*/
                
   //     }

  //  } else {
   //     printf("Myoband instance not available!\n");
  //  } */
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
