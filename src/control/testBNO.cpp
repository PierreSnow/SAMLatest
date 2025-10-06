#include "testBNO.h"
#include "utils/check_ptr.h"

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
    , b1(false)
    , b2(false)
    , b3(false)
    , b4(false)
    , last_b4(false)
    , pot1(0)
    , pot2(0)
    , first_time(true)
    , b4_curr(false)
    , indicator(false)
    , mode_(0)
    , time_loop(0)
    , indicator_trajectory(false)
    , traj_start_time(0.0)
    , last_b2(false)
    , prev_slave(0)   
    , outputFile_("control_data.txt")
    , z1(0)
    , z2(0)
    , z1_plus(0)
    , z2_plus(0)
    , h(0.005)
    , diff_est_vel(0)
    , t_m(0)
{
    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }

    int port = 45459;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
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

    roboclaw.init("/dev/ttyACM0", 115200, 0x80, RC::RoboClaw::M1);
    //roboclaw.init("/dev/ttyAMA0", B230400, 0x80, RC::RoboClaw::M1);
    roboclaw.set_encoder_position(0);  

}

TestBNO::~TestBNO()
{
    stop_and_join();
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
        pitch = std::copysign(M_PI / 2, sinp) * 180.0 / 3.14;  // 防止超出范围
    else
        pitch = std::asin(sinp) * 180.0 / 3.14;

    // 计算 Yaw (Z 轴旋转)
    double siny_cosp = 2 * (qw * qz + qx * qy);
    double cosy_cosp = 1 - 2 * (qy * qy + qz * qz);
    yaw = std::atan2(siny_cosp, cosy_cosp) * 180 / 3.14;
}



void TestBNO::loop(double dt, clock::time_point now)
{
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    //printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);

    double t = std::chrono::duration<double>(now - startTime_).count();
    double startTime_loop = t;
    if (first_loop) {
        double time_loop = t;
        qw_0 = quat[0];
        qx_0 = quat[1];
        qy_0 = quat[2];
        qz_0 = quat[3];

        first_loop = false;
    }

    double qw = quat[0];
    double qx = quat[1]-qx_0;
    double qy = quat[2]-qy_0;
    double qz = quat[3]-qz_0;

    printf("%.2f\t%.2f\t%.2f\t%.2f\n", qw, qx, qy, qz);
    double roll, pitch, yaw;
    quaternionToEulerAngles(qw, qx, qy, qz, roll, pitch, yaw);
    printf("%.2f\t%.2f\t%.2f\t%.2f\n", roll, pitch, yaw);

//-----get the button information-----------------------------------------------------------------
    if (socket_.available()) {
        std::vector<std::byte> buf = socket_.receive();
        if (buf.size() == 6) {
            this->b1  = std::to_integer<int>(buf[0]) != 0;
            this->b2  = std::to_integer<int>(buf[1]) != 0;
            this->b3  = std::to_integer<int>(buf[2]) != 0;
            this->b4  = std::to_integer<int>(buf[3]) != 0;
            this->pot1 = std::to_integer<int>(buf[4]);
            this->pot2 = std::to_integer<int>(buf[5]);

            printf("%u\t%u\t%u\t%u\t%d\t%d\n",
                this->b1, this->b2, this->b3, this->b4, this->pot1, this->pot2);       

            // 检测b1上升沿
            if (b1 && !last_b1) {
                mode_ = (mode_ + 1) % 3; // 假设有3种模式，循环切换
                std::cout << "模式切换到: " << mode_ << std::endl;
            }                   
            last_b1 = b1;
            b4_curr = b4;   // 仅在拿到有效帧时更新本轮b4      
            indicator =true;
        } else {
            std::cout << "Received " << buf.size() << " bytes instead of 6" << std::endl;
        }
    }
//------------------------------------------------------------------------------------ 

    if (indicator&&first_time) {
        first_time = false; 
    } else {     
        if (b4_curr != last_b4)
        {
            std::cout << "b4 changed from " << last_b4 << " to " << b4_curr << std::endl;
            // change the motor brake 

            bool motor_state = robot_->joints.elbow_flexion_KtechMG4010i36->readBrakeStatus(); //1代表已经锁住了

            if (motor_state)
            {
                robot_->joints.elbow_flexion_KtechMG4010i36->releaseBrake();
            }
            else
            {
                robot_->joints.elbow_flexion_KtechMG4010i36->setBrake();
            }
            
        }

    }

    last_b4 = b4_curr;  

    double theta_d = 0;
    double dottheta_d = 0;
    double sign_e1 = 0;
    double sign_e2 = 0;
    double sign_e3 = 0;
    //double lamda1 = 50;

    double lamda1 = 30; //

    double lamda2 = 700;

    double mw = 12.5*2;
    double alpha = 0.95;    


    int32_t encoderPosition = roboclaw.read_encoder_position();
    float SlaveAngle = static_cast<float>(encoderPosition)*360/(512*4);  
    std::cout << "SlaveAngle: " << SlaveAngle << std::endl; 
    double theta = SlaveAngle;
    double dotthetaBD = theta - prev_slave;
 
    double xf = -90*3.14/180;
    double tf = pot1/255.0*2+2;
    double t_m = invHermite(theta*3.14/180, xf, tf); 


    double dottheta = diff_est_vel; 
    prev_slave = theta;

    switch (mode_) {
    case 0:
        std::cout << "No mode" << std::endl;
        break;
    case 1: {
        std::cout << "Torque control mode" << std::endl;

        double current_torque_control = pot2/255.0*120;
        std::cout << "current_value: " << current_torque_control<< std::endl;  

        robot_->joints.elbow_flexion_KtechMG4010i36->set_current(current_torque_control);

        break;
    }
    case 2:{


        std::cout << "Trajectory mode" << std::endl;

        //if (b2 && !last_b2)
        std::cout << "last_b2: " << last_b2 << std::endl;  
        if (b2 && !last_b2)
        {
            std::cout << "Start trajectory!" << std::endl;
            traj_start_time = t;  // 记录进入该if的时间（秒）
            std::cout << "t: " << t << std::endl;  
            indicator_trajectory = true;
        }
        if (b3)
        {
            indicator_trajectory = false;
        }

        if (indicator_trajectory)
        {

            if (first_loopV2)
            {
                t_0 = t_m;
                x_init = theta*3.14/180;
                z1 = theta;
                first_loopV2 = false;
            }
            
            std::cout << "Starting!" << std::endl;  

            double xf = -90*3.14/180;
            double tf = pot1/255.0*2+2;
            //double t_m = invHermite(theta*3.14/180, xf, tf);
            //std::cout << "t_m: " << t_m << std::endl;   
            double t_loop = t-traj_start_time;
            std::cout << "t_m: " << t_m << std::endl;   
            std::cout << "t_0: " << t_0 << std::endl;  
            std::cout << "t_loop: " << t_loop << std::endl;              
            std::cout << "x_init: " << x_init << std::endl;

            if (t_loop<=tf)
            {
                double tau = t_loop/tf;
                theta_d = ((xf-x_init)*(6*pow(tau, 5) - 15*pow(tau, 4) + 10*pow(tau, 3)))+x_init; 
                dottheta_d = ((xf-x_init)*(30*pow(tau, 4) - 60*pow(tau, 3) + 30*pow(tau, 2)));
                std::cout << "theta_d: " << theta_d << std::endl; 
            }
            else
            {
                theta_d = xf;
                dottheta_d = 0;
                std::cout << "theta_d: " << theta_d << std::endl; 
            }

            //theta_d = -90*3.14/180;
            //dottheta_d = 0;
            std::cout << "theta: " << theta << std::endl;  

            double e1 = theta_d - theta*3.14/180;

            std::cout << "e1: " << e1 << std::endl; 

            double e2 = dottheta_d - dottheta*3.14/180;
            double e3 = prev_e3 + (e1+prev_e1)/2;
            if (e1>=0)
            {
                sign_e1 =1.0;    
            }
            else
            {
                sign_e1 =-1.0; 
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

            double ki = 55;
            double g = 9.81;
            double mf = 1.7;
            double lb = 0.15;

            double current_a =  (lamda1 * pow(std::abs(e2), alpha) * sign_e2 + lamda2 * pow(std::abs(e1), alpha / (2.0 - alpha)) * sign_e1+ mw*pow(abs(e3),alpha/(3-2*alpha))*sign_e3)+ ki*mf*g*std::sin(theta*3.14/180)*lb;

            robot_->joints.elbow_flexion_KtechMG4010i36->set_current(-current_a);
            std::cout << "current: " << current_a << std::endl; 


            double lamda_1 = 80*0.7; 
            double lamda_2 = 80*0.7;

            double theta_1 = 0.6;
            double theta_2 = 0.6;

            double diff_alpha = 0.9;
            double diff_mu = 10; 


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


            outputFile_ << std::fixed << std::setprecision(3) << t_loop << " "<< theta <<" "<< dotthetaBD << " "<< theta_d << " "<< dottheta_d <<" "<< diff_est_vel << " " << -current_a << " " << std::endl; 


        }
        
        if (!indicator_trajectory)
        {
            std::cout << "Shut down!" << std::endl;
            robot_->joints.elbow_flexion_KtechMG4010i36->set_current(0);
            prev_e1 = 0;
            prev_e3 = 0;   
            first_loopV2 = true;
        }        
        
        last_b2 = b2;  
        break;
    }
    
    }
    



}



