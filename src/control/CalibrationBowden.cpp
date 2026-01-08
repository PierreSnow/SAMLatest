#include "CalibrationBowden.h"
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

    robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(360);
    double motor_position = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    double prev_motor_position = motor_position;

    double abs_error_position = abs(motor_position - prev_motor_position);


    robot_->joints.elbow_flexion_KtechMG4005v2->stop_motor();

}