#include "testBNO.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"
//#include <fstream>  
//#include <sys/ioctl.h>
//#include <fcntl.h>
//#include <unistd.h>
//#include <sys/ioctl.h>
//#include <linux/i2c-dev.h>

double invHermite(double theta_d, double xf, double tf, double tol = 1e-10)
{
    double y = theta_d / xf;
    if (y <= 0.0) return 0.0;
    if (y >= 1.0) return tf;

    double lo = 0.0, hi = 1.0;
    while (hi - lo > tol) {
        double mid = 0.5 * (lo + hi);
        double g = 6 * pow(mid, 5) - 15 * pow(mid, 4) + 10 * pow(mid, 3);
        if (g < y)
            lo = mid;
        else
            hi = mid;
    }

    double tau = 0.5 * (lo + hi);
    return tau * tf;  // 返回时间 t
}



TestBNO::TestBNO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test BNO", 0.005)
    , robot_(robot)
    , outputFile_("imu_data.txt")
    , indicator(false)
    , prev_e1(0)
    , prev_e3(0)
    , indicator_mode(false)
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

    //roboclaw.init("/dev/ttyACM0", 115200, 0x80, RC::RoboClaw::M1);
    //roboclaw.set_encoder_position(0);      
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
  


void TestBNO::loop(double dt, clock::time_point now)
{
    
    }

    




    //double  x1_d = 0;
    //double  k = 1;

    //int x1 = robot_->joints.elbow_flexion_KtechMG4010i10->pos();    
    //int v_a = k*(x1_d-x1);
    
    //robot_->joints.elbow_flexion_KtechMG4010i36->set_current(motor_current);
    //robot_->joints.elbow_flexion_KtechMG4010i10->set_velocity(v_a);


    //printf("%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3], roll, pitch, yaw);
    //outputFile_ << std::fixed << std::setprecision(3) << qw << ' '<< qx << ' ' << qy <<  ' ' << qz << ' '<< roll << ' ' << pitch <<  ' ' << yaw << ' '<<std::endl; 


