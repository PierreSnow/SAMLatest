#include "testBNO.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"

TestBNO::TestBNO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test BNO", 0.01)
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

    lawImu_.setParams(3., 5. * M_PI / 180.);  // Parameters for IMU-based control law
    robot_->joints.elbow_flexion_KtechMG4010i36->init_encoder();
    robot_->sensors.myoband->connected();   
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
    startTime_ = clock::now();
    return true;
}

void TestBNO::cleanup()
{
    robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();    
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


double TestBNO::differentiateSecondary(double h, double SecondaryAngle)
{
    // 参数或常量可以改为类成员或传入参数（此处按你原代码中的常量使用）
    double lamda_1 = 80 * 0.7;
    double lamda_2 = 80 * 0.7;
    double theta_1 = 0.6;   
    double theta_2 = 0.6;
    double diff_alpha = 0.90;
    double diff_mu = 4;

    double diff_e1 = SecondaryAngle - z1;

    double N_theta1, E1_plus;
    if ((1 - theta_1) * pow(fabs(diff_e1), 1 - diff_alpha) < (lamda_1 * diff_mu * h)) {
        N_theta1 = (1 - theta_1) * pow(fabs(diff_e1), 1 - diff_alpha) * ((diff_e1 > 0) - (diff_e1 < 0)) / (lamda_1 * diff_mu * h);
        E1_plus = 1.0;
    } else {
        N_theta1 = (diff_e1 > 0) - (diff_e1 < 0);
        E1_plus = 0.0;
    }

    double N_theta2, E2_plus;
    if ((1 - theta_2) * pow(fabs(diff_e1), 2 * (1 - diff_alpha)) < (lamda_2 * diff_mu * diff_mu * h * h)) {
        N_theta2 = (1 - theta_2) * pow(fabs(diff_e1), 2 * (1 - diff_alpha)) * ((diff_e1 > 0) - (diff_e1 < 0)) / (lamda_2 * diff_mu * diff_mu * h * h);
        E2_plus = 1.0;
    } else {
        N_theta2 = (diff_e1 > 0) - (diff_e1 < 0);
        E2_plus = 0.0;
    }

    z2_plus = z2 + E1_plus * h * lamda_2 * pow(diff_mu, 2) * pow(fabs(diff_e1), 2 * diff_alpha - 1) * N_theta2;
    z1_plus = z1 + h * (z2_plus + lamda_1 * diff_mu * pow(fabs(diff_e1), diff_alpha) * N_theta1);

    z1 = z1_plus;
    z2 = z2_plus;

    return z2_plus; // diff_est_vel
}


double TestBNO::differentiateMain(double h, double Mainangle)
{
    // 参数或常量可以改为类成员或传入参数（此处按你原代码中的常量使用）
    double lamda_1 = 80 * 0.7;
    double lamda_2 = 80 * 0.7;
    double theta_1 = 0.6;
    double theta_2 = 0.6;
    double diff_alpha = 0.95;
    double diff_mu = 4;

    double diff_e1 = Mainangle - z3;

    double N_theta1, E1_plus;
    if ((1 - theta_1) * pow(fabs(diff_e1), 1 - diff_alpha) < (lamda_1 * diff_mu * h)) {
        N_theta1 = (1 - theta_1) * pow(fabs(diff_e1), 1 - diff_alpha) * ((diff_e1 > 0) - (diff_e1 < 0)) / (lamda_1 * diff_mu * h);
        E1_plus = 1.0;
    } else {
        N_theta1 = (diff_e1 > 0) - (diff_e1 < 0);
        E1_plus = 0.0;
    }

    double N_theta2, E2_plus;
    if ((1 - theta_2) * pow(fabs(diff_e1), 2 * (1 - diff_alpha)) < (lamda_2 * diff_mu * diff_mu * h * h)) {
        N_theta2 = (1 - theta_2) * pow(fabs(diff_e1), 2 * (1 - diff_alpha)) * ((diff_e1 > 0) - (diff_e1 < 0)) / (lamda_2 * diff_mu * diff_mu * h * h);
        E2_plus = 1.0;
    } else {
        N_theta2 = (diff_e1 > 0) - (diff_e1 < 0);
        E2_plus = 0.0;
    }

    z4_plus = z4 + E1_plus * h * lamda_2 * pow(diff_mu, 2) * pow(fabs(diff_e1), 2 * diff_alpha - 1) * N_theta2;
    z3_plus = z3 + h * (z4_plus + lamda_1 * diff_mu * pow(fabs(diff_e1), diff_alpha) * N_theta1);

    z3 = z3_plus;
    z4 = z4_plus;

    return z4_plus; // diff_est_vel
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
    //double t_us = std::chrono::duration_cast<std::chrono::microseconds>(now - startTime_).count();
    //double t = t_us * 1e-6;  
    double t = std::chrono::duration<double>(now - startTime_).count()-0.01;

    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    double qw = quat[0];
    double qx = quat[1];
    double qy = quat[2];
    double qz = quat[3];



    double f = 0.125; 
    double s_a = 36*10*sin(f*2*3.14*(t));
    double v_a = 36*10*2*3.14*f*cos(f*2*3.14*(t));
    //double t = std::chrono::duration<double>(now-0).count();    
    getQuatFromImu();
    lawImu_.computeDiffMat(quatRecord_);
    double imu_position = lawImu_.getFlexExtAng();
    //double imu_position = lawImu_.getPronoSupAng();
    lawImu_.computeJointAngles(0, "zy");
    lawImu_.computeJointVelocities();
 
    //double motor_position = robot_->joints.elbow_flexion_KtechMG4005v2->pos();
    //double motor_position = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    //double elbow_velocity = 10*lawImu_.getFlexExtVel(); 
    //double elbow_velocity = 10*motor_position; 
    
    double abs_error_imu_pos = abs(imu_position - prev_imu_position);
    if (abs(abs_error_imu_pos)>5)//
    {
        imu_position = prev_imu_position;
        printf("calculate mistake");
    }
    prev_imu_position = imu_position;

    //检查算法是不是有问题

    int32_t encoderPosition = roboclaw.read_encoder_position();
    double SecondaryAngle = static_cast<float>(encoderPosition)*360/(2048*4);    
    //printf("SecondaryAngle: %.2f deg/s\n",  SecondaryAngle); ************
    double vm = 0;

    if (t>=6*1.0/f)
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
        robot_->joints.elbow_flexion_KtechMG4005v2->stop_motor();        
        exit(0); 
    }else
    {
        robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(v_a);        

        motor_position  =  robot_->joints.elbow_flexion_KtechMG4010i36->pos();
        abs_motor_position_error = abs(motor_position-prev_motor_position);
        if (abs_motor_position_error>100)
        {
            motor_position = prev_motor_position;
        }
        prev_motor_position = motor_position;


        //double elbow_velocity = 3*10*motor_position;
        //double elbow_velocity = 3*10*lawImu_.getFlexExtVel();   
        double elbow_velocity = 3*10*imu_position;  

        double abs_error = abs(elbow_velocity-elbow_prev_velocity);
        if (abs_error>500)
        {
            elbow_velocity = elbow_prev_velocity;
            printf("calculate mistake");
        }
        elbow_prev_velocity = elbow_velocity;

        //printf("Elbow velocity: %.2f deg/s\n",  elbow_velocity);************         

        //double error_velocity = elbow_velocity - v_a;

        //robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(elbow_velocity);

        //robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(error_velocity);

        double diff_est_vel_sec = differentiateSecondary(h, SecondaryAngle);

        double error_velocity = (elbow_velocity/10 - diff_est_vel_sec)*10*1.5;

        double omega_cmd = a0 * elbow_velocity + a1 * omega_ref_prev-b1* omega_cmd_prev;

        // update states
        omega_ref_prev = elbow_velocity;
        omega_cmd_prev = omega_cmd;
        
        //robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(elbow_velocity);
        robot_->joints.elbow_flexion_KtechMG4005v2->set_velocity(omega_cmd +error_velocity);


        double filtre_alpha = 1;
        //double smooth_imu = differentiateSecondary(h, imu_position);
        double smooth_imu = (1-filtre_alpha)*prev_smooth_imu+filtre_alpha*imu_position+0.05*prev_imu_position*0;
        prev_smooth_imu = smooth_imu;
        prev_imu_position = imu_position;

        emgs_rms_ = robot_->sensors.myoband->get_emgs_rms();     
        printf("EMG1: %d", emgs_rms_[5]);           
        outputFile_ << std::fixed << std::setprecision(3) << t << " "<< elbow_velocity <<" "<< SecondaryAngle << " "<<  v_a <<" "<< imu_position <<" "<< smooth_imu <<" "<<motor_position<< " "<<elbow_velocity<< " "<<diff_est_vel_sec<< " "<<pitch<< " "<<qx<<" "<<qy<<" "<<qz<<" "<<qw<<std::endl;

    }

}

