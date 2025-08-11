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
    robot_->joints.elbow_flexion_KtechMG4010i36->init_encoder();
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

    double freq = 5;
    double amp = 5;
    double t = std::chrono::duration<double>(now - startTime_).count();
    double K = 60;
    double theta_d = 36*amp*sin(freq*2*3.14*t); // Desired angle in degrees, oscillating with time

    theta = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    //usleep(5000);
    //double external_encoder_pos = robot_->joints.elbow_flexion_KtechMG4010i36->get_external_encoder_pos();  

    double e = theta_d-theta;
    double v_a = 36*amp*freq*2*3.14*cos(freq*2*3.14*t);

    //double v_a = 40*10*2*3.14*cos(2*3.14*t)*1000;

    int32_t encoderPosition = roboclaw.read_encoder_position();
    float SlaveAngle = -static_cast<float>(encoderPosition)*360/(512*4);           


    std::cerr << t << std::endl;
    std::cerr << theta_d << std::endl;
    std::cerr << "Motor angle" << theta << std::endl;

    std::cerr << "SlaveAngle" <<  SlaveAngle << std::endl;

    //std::cerr << external_encoder_pos << std::endl;

    //theta = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(v_a);
    if (t>=5)
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
    }
    else
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(v_a);
        //theta = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(360);
        outputFile_ << std::fixed << std::setprecision(3) << t << " "<< theta_d <<" "<< theta << " "<< SlaveAngle << std::endl; 
    }
    

}