#include "CharacBowden.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"
#include <fstream>  

CharacBowden::CharacBowden(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Charac Bowden", 0.02)
    , robot_(robot)
    , outputFile_("bowden_data.txt")
{
    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Charac Bowden is missing components");
    }

    if (!outputFile_.is_open()) {
        std::cerr << "无法打开文件" << std::endl;
    }

    _menu->set_code("characbowden");
    _menu->set_description("Characterize Bowden Cable");
    _menu->add_item("reset", "Reset BNO", [this](std::string args) { robot_->sensors.bnoImu->resetDevice(args); });
    _menu->add_item("status", "Show calib status", [this](std::string) { robot_->sensors.bnoImu->showCalibStatus(); });
    _menu->add_item("ids", "Show device IDs", [this](std::string) { robot_->sensors.bnoImu->showDeviceIds(); });
    _menu->add_item("units", "Show units", [this](std::string) { robot_->sensors.bnoImu->showUnits(); });
    _menu->add_item("read", "Read register", [this](std::string arg) { robot_->sensors.bnoImu->readRegister(arg); });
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
    double t = std::chrono::duration<double>(now - startTime_).count();
    double K = 1;
    double theta_d = 30*sin(2*3.14*t); // Desired angle in degrees, oscillating with time
    double theta = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    //double theta = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    //double velocity_d = K*(theta_d - theta); 
    //robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(velocity_d);
    std::cerr << t << std::endl;
    std::cerr << theta_d << std::endl;
    std::cerr << theta << std::endl;
    outputFile_ << std::fixed << std::setprecision(3) << t << " "<< theta_d <<" "<< theta << std::endl; 

}