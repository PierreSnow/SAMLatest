#include "testBNO.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"
#include <fstream>  
#include "adafruit_ads1115.h"

TestBNO::TestBNO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test BNO", 0.02)
    , robot_(robot)
    , outputFile_("imu_data.txt")
{
    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }


    if (!outputFile_.is_open()) {
        std::cerr << "无法打开文件" << std::endl;
    }

    _menu->set_code("testbno");
    _menu->set_description("Test BNO055");
    _menu->add_item("reset", "Reset BNO", [this](std::string args) { robot_->sensors.bnoImu->resetDevice(args); });
    _menu->add_item("status", "Show calib status", [this](std::string) { robot_->sensors.bnoImu->showCalibStatus(); });
    _menu->add_item("ids", "Show device IDs", [this](std::string) { robot_->sensors.bnoImu->showDeviceIds(); });
    _menu->add_item("units", "Show units", [this](std::string) { robot_->sensors.bnoImu->showUnits(); });
    _menu->add_item("read", "Read register", [this](std::string arg) { robot_->sensors.bnoImu->readRegister(arg); });
}

TestBNO::~TestBNO()
{
    stop_and_join();
    if (outputFile_.is_open()) {
        outputFile_.close();
    }    
}

bool TestBNO::setup()
{
    startTime_ = clock::now();

    return true;
}

void TestBNO::cleanup()
{
}

void quaternionToEulerAngles(double qw, double qx, double qy, double qz, double &roll, double &pitch, double &yaw) {
    // 计算 Roll (X 轴旋转)
    double sinr_cosp = 2 * (qw * qx + qy * qz);
    double cosr_cosp = 1 - 2 * (qx * qx + qy * qy);
    roll = std::atan2(sinr_cosp, cosr_cosp) * 180 / 3.14;

    // 计算 Pitch (Y 轴旋转)
    double sinp = 2 * (qw * qy - qz * qx);
    if (std::abs(sinp) >= 1)
        pitch = std::copysign(M_PI / 2, sinp) * 180 / 3.14;  // 防止超出范围
    else
        pitch = std::asin(sinp) * 180 / 3.14;

    // 计算 Yaw (Z 轴旋转)
    double siny_cosp = 2 * (qw * qz + qx * qy);
    double cosy_cosp = 1 - 2 * (qy * qy + qz * qz);
    yaw = std::atan2(siny_cosp, cosy_cosp) * 180 / 3.14;
}


void TestBNO::loop(double dt, clock::time_point time)
{
    //double theta_d = 0;

    //double quat[4];
    //robot_->sensors.bnoImu->getQuat(quat);
    //double qw = quat[0];
    //double qx = quat[1];
    //double qy = quat[2]+0.01;
    //double qz = quat[3];

    //double roll, pitch, yaw;
    //quaternionToEulerAngles(qw, qx, qy, qz, roll, pitch, yaw);

    //double kp = 3;

    //int32_t motor_current = (int32_t)(kp*(pitch - theta_d));
    //std::cerr << motor_current << std::endl;

    //robot_->joints.elbow_flexion_KtechMG4010i36->set_current(motor_current);

    //printf("%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3], roll, pitch, yaw);
    //outputFile_ << std::fixed << std::setprecision(3) << qw << ' '<< qx << ' ' << qy <<  ' ' << qz << ' '<< roll << ' ' << pitch <<  ' ' << yaw << ' '<<std::endl; 

    bool btn1 = robot_->btn1;   
    bool btn2 = robot_->btn2; 
    bool btn3 = robot_->btn3;
    std::cerr << btn1 << std::endl;
    std::cerr << btn2 << std::endl;
    
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current(0);       
    if (!btn1)
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->set_current(60);
    }
    if (!btn2)
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->set_current(-60);
    } 

    //double  x1_d = 0;
    //double  k = 1;

    //int x1 = robot_->joints.elbow_flexion_KtechMG4010i10->pos();    
    //int v_a = k*(x1_d-x1);
    
    //robot_->joints.elbow_flexion_KtechMG4010i36->set_current(motor_current);
    //robot_->joints.elbow_flexion_KtechMG4010i10->set_velocity(v_a);


    //printf("%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3], roll, pitch, yaw);
    //outputFile_ << std::fixed << std::setprecision(3) << qw << ' '<< qx << ' ' << qy <<  ' ' << qz << ' '<< roll << ' ' << pitch <<  ' ' << yaw << ' '<<std::endl; 

}

