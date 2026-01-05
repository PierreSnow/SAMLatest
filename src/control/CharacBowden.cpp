#include "CharacBowden.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"
#include <fstream> 

CharacBowden::CharacBowden(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Charac Bowden", 0.005)
    , robot_(robot)
    , outputFile_("bowden_data.txt")
    , ei(0)
    , theta(0)
{
    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Charac Bowden is missing components");
    }

    if (!outputFile_.is_open()) {
        std::cerr << "无法打开文件" << std::endl;
    }
    robot_->joints.elbow_flexion_KtechMG4005v2->init_encoder();
    _menu->set_code("characbowden");
    _menu->set_description("Characterize Bowden Cable");
    _menu->add_item("reset", "Reset BNO", [this](std::string args) { robot_->sensors.bnoImu->resetDevice(args); });
    _menu->add_item("status", "Show calib status", [this](std::string) { robot_->sensors.bnoImu->showCalibStatus(); });
    _menu->add_item("ids", "Show device IDs", [this](std::string) { robot_->sensors.bnoImu->showDeviceIds(); });
    _menu->add_item("units", "Show units", [this](std::string) { robot_->sensors.bnoImu->showUnits(); });
    _menu->add_item("read", "Read register", [this](std::string arg) { robot_->sensors.bnoImu->readRegister(arg); });

    roboclaw.init("/dev/ttyACM0", 115200, 0x80, RC::RoboClaw::M1);
    roboclaw.set_encoder_position(0);  
  
}

CharacBowden::~CharacBowden()
{
    stop_and_join();
    if (outputFile_.is_open()) {
        outputFile_.close();
    }    
}

bool CharacBowden::setup()
{
    startTime_ = clock::now();
    return true;
}

void CharacBowden::cleanup()
{

}



void CharacBowden::loop(double dt, clock::time_point now)
{

    double t = std::chrono::duration<double>(now - startTime_).count()-0.01;
    double K = 60;
    double f = 1;
    double theta_d = 36*10*sin(f*2*3.14*t); // Desired angle in degrees, oscillating with time

    theta = robot_->joints.elbow_flexion_KtechMG4005v2->pos();
    //usleep(5000);
    //double external_encoder_pos = robot_->joints.elbow_flexion_KtechMG4005v2->get_external_encoder_pos();  

    double omega_0 = 2500.0*0.3; // Adjust this value based on system characteristics
    double omega_d = 32*10;

    double e = theta_d-theta;
    double v_a = 10*10*2*3.14*f*cos(f*2*3.14*(t+0.25/f));


    //double diff_est_vel;
    double ev = v_a - diff_est_vel*10;
    double omega_cmd = a0 * v_a + a1 * omega_ref_prev-b1 * omega_cmd_prev;

    omega_cmd = omega_cmd;
    // update states
    omega_ref_prev = v_a;
    omega_cmd_prev = omega_cmd;

    //double v_a = 40*10*2*3.14*cos(2*3.14*t)*1000;
    

    int32_t encoderPosition = roboclaw.read_encoder_position();
    float SlaveAngle = -static_cast<float>(encoderPosition)*360/(2048*4);           


    std::cerr << t << std::endl;
    std::cerr << theta_d << std::endl;
    std::cerr << "Motor angle" << theta << std::endl;

    std::cerr << "SlaveAngle" <<  SlaveAngle << std::endl;


    double lamda_1 = 80*0.7; 
    double lamda_2 = 80*0.7;

    double theta_1 = 0.6;
    double theta_2 = 0.6;

    double diff_alpha = 0.9;
    double diff_mu = 7; 


    // differentiator 主体
    double diff_e1 = SlaveAngle - z1;
    // Projector N_theta1 theta参数用于降低噪声
    double N_theta1, E1_plus;
    if ((1-theta_1) * pow(fabs(diff_e1), 1 - diff_alpha) < (lamda_1 * diff_mu * h)) {
        N_theta1 = (1-theta_1) * pow(fabs(diff_e1), 1 - diff_alpha) * ((diff_e1 > 0) - (diff_e1 < 0)) / (lamda_1 * diff_mu * h);
        E1_plus = 1.0;
    } else {
        N_theta1 = (diff_e1 > 0) - (diff_e1 < 0);  // sign function
        E1_plus = 0.0;
    }

    // Projector N_theta2
    double N_theta2, E2_plus;
    if ((1-theta_2) * pow(fabs(diff_e1), 2 * (1 - diff_alpha)) < (lamda_2 * diff_mu * diff_mu * h * h)) {
        N_theta2 = (1-theta_2) * pow(fabs(diff_e1), 2 * (1 - diff_alpha)) * ((diff_e1 > 0) - (diff_e1 < 0)) / (lamda_2 * diff_mu * diff_mu * h * h);
        E2_plus = 1.0;
    } else {
        N_theta2 = (diff_e1 > 0) - (diff_e1 < 0);  // sign function
        E2_plus = 0.0;
    }

    // 添加 differentiator 预测的速度
    z2_plus = z2 + E1_plus * h * lamda_2 * pow(diff_mu, 2) * pow(fabs(diff_e1), 2 * diff_alpha - 1) * N_theta2;
    z1_plus = z1 + h * (z2_plus + lamda_1 * diff_mu * pow(fabs(diff_e1), diff_alpha) * N_theta1);

    diff_est_vel = z2_plus; 

    z1 = z1_plus;
    z2 = z2_plus;

    if (t>=8)
    {
        robot_->joints.elbow_flexion_KtechMG4005v2->stop_motor();
        exit(0); 
    }
    else
    {
        if (abs(v_a)<20*10||(v_a-prev_v_a)*v_a>0)
        //if (abs(v_a)<20*10)        
        {
            robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(omega_cmd);
        }
        else
        {
            theta = robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(v_a);
        }
        prev_v_a = v_a;
        //theta = robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(omega_cmd);
        //theta = robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(v_a);
        outputFile_ << std::fixed << std::setprecision(3) << t << " "<< theta_d <<" "<< v_a << " "<< SlaveAngle << " "<< diff_est_vel<<" " << omega_cmd<<std::endl; 
    }

}