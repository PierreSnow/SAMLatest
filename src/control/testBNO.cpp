#include "testBNO.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"

TestBNO::TestBNO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test BNO", 0.005)
    , robot_(robot)
    , outputFile_("control_data.txt")
    , indicator(false)
    , prev_e1(0)
    , prev_e3(0)
    , indicator_mode(false)
    , is_initialized_(false)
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

    lawImu_.setParams(1., 5. * M_PI / 180.);  // Parameters for IMU-based control law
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
    tareImu();

    roboclaw.init("/dev/ttyACM0", 115200, 0x80, RC::RoboClaw::M1);
    roboclaw.set_encoder_position(0);  
    return true;
}

void TestBNO::cleanup()
{
    robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();    
}

void quaternionToEulerAngles(double qw, double qx, double qy, double qz, double &roll, double &pitch, double &yaw) {
    double sinr_cosp = 2 * (qw * qx + qy * qz);
    double cosr_cosp = 1 - 2 * (qx * qx + qy * qy);
    roll = std::atan2(sinr_cosp, cosr_cosp) * 180 / 3.14;


    double sinp = 2 * (qw * qy - qz * qx);
    if (std::abs(sinp) >= 1)
        pitch = std::copysign(M_PI / 2, sinp) * 180 / 3.14;  // 防止超出范围
    else
        pitch = std::asin(sinp) * 180 / 3.14;

    double siny_cosp = 2 * (qw * qz + qx * qy);
    double cosy_cosp = 1 - 2 * (qy * qy + qz * qz);
    yaw = std::atan2(siny_cosp, cosy_cosp) * 180 / 3.14;
}


void TestBNO::getQuatFromImu()
{
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();      

}


void TestBNO::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}


void TestBNO::loop(double dt, clock::time_point now)
{
    double t = std::chrono::duration<double>(now - startTime_).count();
    getQuatFromImu();
    // Compute angular velocities to compensate measured IMU orientation offset
    lawImu_.computeDiffMat(quatRecord_);
    lawImu_.computeJointAngles(0, "zy");
    lawImu_.computeJointVelocities();
 
    //robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(elbow_velocity);
    double motor_position = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    double elbow_velocity = -36*lawImu_.getFlexExtVel();  
    printf("Elbow motor pos: %.2f deg\n",  motor_position); 
    // safe condition
    if (motor_position<0 && elbow_velocity<0)
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0);
    }else
    {  
        robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(elbow_velocity);
    }
    int32_t encoderPosition = roboclaw.read_encoder_position();
    double SecondaryAngle = -static_cast<float>(encoderPosition)*360/(512*4);     
    outputFile_ << std::fixed << std::setprecision(3) << t << " "<< elbow_velocity <<" "<< SecondaryAngle << " "<< std::endl;

}

