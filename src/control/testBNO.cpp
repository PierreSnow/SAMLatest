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
    double adc2Value_ = robot_->sensors.adc2->readADC_SingleEnded(1);
    std::cout << "ADC Value: " << adc2Value_ << std::endl; 
    double t = std::chrono::duration<double>(now - startTime_).count();
    double startTime_loop = t;

    bool btn1 = robot_->btn1;   
    bool btn2 = robot_->btn2; 
    bool btn3 = robot_->btn3;

    robot_->joints.elbow_flexion_KtechMG4010i36->set_current(0); 

    double lamda1 = 15;
    double lamda2 = 800;
    double theta = robot_->joints.elbow_flexion_KtechMG4010i36->pos(); // 角度转换为弧度
    double dottheta = robot_->joints.elbow_flexion_KtechMG4010i36->get_velocity(); // 角速度转换为弧度每秒
    
    std::cout << "Position: " << theta << std::endl; 
    std::cout << "Velocity: " << dottheta << std::endl;     

    static bool first_loop = true;
    static double time_loop = 0;    
    double theta_d = 0;
    double dottheta_d =0;
    double tf = 1+2*adc2Value_/26500;
    double sign_e1 = 0;
    double sign_e2 = 0;
    double alpha = 0.9
    ; // 0.5
    double current = 0;
    double torque =0;

    float prevslave = 0;
    double sign_e3 = 0;
    double mw = 0;  
    bool indicator_mode_loop;

    double xf1 = -90*3.14/180; 
    //double t_loop = invHermite(theta*3.14/180, xf1, tf);
    //std::cout << "t_loop: " << t_loop << std::endl; 
    double tau = 0;
    double t_m = invHermite(theta*3.14/180, xf1, tf);
    std::cout << "t_m: " << t_m << std::endl; 
    if (!btn1 && !btn2)
    {   
        indicator_mode = !indicator_mode;
        usleep(10000);
    } 
    std::cout << "indicator_mode: " << indicator_mode << std::endl; 
    if (indicator_mode)
    {
        if (!btn1 || indicator)
        {
            if (first_loop) {
                time_loop = t;
                first_loop = false;
            }
            indicator = true;
            //double theta_d = 90;
            //double dottheta_d = 0;

            double xf = -90*3.14/180; 
            //double t_loop = t-time_loop;

            //double tau = solve_tau(theta, xf);
            //tf = 1+2*adc2Value_/26500;
            //double t_loop = invHermite(theta, xf, tf);
            //double t_m = invHermite(theta*3.14/180, xf, tf);
            double t_loop = t-time_loop+t_m;

            //double tau = t_loop/tf;
            std::cout << "t_loop: " << t_loop << std::endl; 
            std::cout << "tf: " << tf << std::endl; 
            //std::cout << "t_loop: " << t_loop << std::endl; 
            //std::cout << "tf: " << tf << std::endl; 

            if (t_loop<=tf)
            {
                //tf = 1+2*adc2Value_/26500;
                tau = t_loop/tf;
                theta_d = ((xf)*(6*pow(tau, 5) - 15*pow(tau, 4) + 10*pow(tau, 3))); 
                dottheta_d = ((xf)*(30*pow(tau, 4) - 60*pow(tau, 3) + 30*pow(tau, 2)));
            }
            else
            {
                theta_d = xf;
                dottheta_d = 0;
            }

            // 加入twisting controller跟踪轨迹 
            double e1 = theta_d - theta*3.14/180;
            double e2 = dottheta_d - dottheta*3.14/180;
            double e3 = prev_e3 + (e1+prev_e1)/2;
            if (e1>=0)
            {
                sign_e1 =1;    
            }
            else
            {
                sign_e1 =-1; 
            }

            if (e2>=0)
            {
                sign_e2 =1;    
            }
            else
            {
                sign_e2 =-1; 
            }        

            if (e3>=0)
            {
                sign_e3 =1;    
            }
            else
            {
                sign_e3 =-1; 
            }        

            prev_e3 = e3;
            prev_e1 = e1;

            std::cout << "e3: " << e3 << std::endl; 

            current = lamda1*pow(abs(e2),alpha)*sign_e2+lamda2*pow(abs(e1),alpha/(2-alpha))*sign_e1+mw*pow(abs(e3),alpha/(3-2*alpha))*sign_e3;
            //current = torque*1000*0.2*0;

            robot_->joints.elbow_flexion_KtechMG4010i36->set_current(current);


            //int32_t encoderPosition = roboclaw.read_encoder_position();
            //float SlaveAngle = static_cast<float>(encoderPosition)*360/(512*4);  

            std::cout << "Current: " << current << std::endl; 
            outputFile_ << std::fixed << std::setprecision(3) << t_loop << " "<< theta <<" "<< dottheta << " "<< theta_d << " "<< dottheta_d <<" "<< std::endl; 

        }
        if (!btn2)
        {   
            indicator = false;
            first_loop = true;
            prev_e3 = 0;
            prev_e1 = 0;
            robot_->joints.elbow_flexion_KtechMG4010i36->set_current(0);
        } 
    }
    else
    {
        double current_a = (adc2Value_/26500)*120;        
        if (!btn1 || indicator)
        {

            indicator = true;
            current_a = 80*sin(-theta*3.14/180); 
            robot_->joints.elbow_flexion_KtechMG4010i36->set_current(-current_a);
        }

        std::cout << "Current: " << current_a << std::endl; 
        if (!btn2)
        {   
            indicator = false;
            prev_e3 = 0;
            prev_e1 = 0;            
            robot_->joints.elbow_flexion_KtechMG4010i36->set_current(0);
        }         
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

