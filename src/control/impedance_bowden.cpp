#include "impedance_bowden.h"
#include "utils/check_ptr.h"

ImpedanceBowden::ImpedanceBowden(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("ImpedanceBowden", 0.01)
    , robot_(robot)
    , _elbowangle(0)
    , _elbowangleprev(0)
    , _elbowvelocity(0)
    , outputFile_("impedance_data.txt")
    , _e1(0)
    , _e2(0)
    , _sign_e1(0)
    , _sign_e2(0)
    , adc0Value_(0)
    , _thetad(0)
{

    if (!check_ptr(robot_)) {
        throw std::runtime_error("missing components");
    }

    if (!outputFile_.is_open()) {
        std::cerr << "无法打开文件" << std::endl;
    }

    _menu->set_code("impedancebowden");
    _menu->set_description("ImpedanceBowden");
    robot_->joints.elbow_flexion_KtechMG4010i36->init_encoder();

}

ImpedanceBowden::~ImpedanceBowden()
{
    stop_and_join();
    if (outputFile_.is_open()) {
        outputFile_.close();
    }        
}

bool ImpedanceBowden::setup()
{
    return true;
}

void ImpedanceBowden::cleanup()
{
}

void ImpedanceBowden::loop(double dt, clock::time_point time)
{

    double _thetad = 30; 
    double velocity_d = 0;

    double mu = 1;
    double mv = 20;
    double alpha = 0.9;

    _elbowangle = robot_->joints.elbow_flexion_KtechMG4010i36->pos();

    //float torque_value = mu*pow(abs(e2),alpha)*e2/abs(e2)+mv*pow(abs(e1),alpha/(2-alpha))*e1/abs(e1);
    //int32_t motor_current = mu*pow(abs(_e2),alpha)*sign_e2+mv*pow(abs(_e1),alpha/(2-alpha))*sign_e1;
    adc0Value_ = robot_->sensors.adc2->readADC_SingleEnded(1); 
    //int32_t motor_current = (int32_t)(kp*(-_elbowangle + theta_d)+kd*(-_elbowvelocity));    
    //发出力矩控制
    double act_current = robot_->joints.elbow_flexion_KtechMG4010i36->get_current();    // read current
    double act_velocity = robot_->joints.elbow_flexion_KtechMG4010i36->get_velocity(); //read velocity
    //robot_->joints.elbow_flexion_KtechMG4010i36->set_current(adc0Value_/200);

    _e1 = -_elbowangle + _thetad;
    _e2 = velocity_d -act_velocity; 

    if (_e1>=0)
    {
        _sign_e1 =1;    
    }
    else
    {
        _sign_e1 =-1; 
    }

    if (_e2>=0)
    {
        _sign_e2 =1;    
    }
    else
    {
        _sign_e2 =-1; 
    }

    int32_t motor_current = (int32_t)(mu*pow(abs(_e2),alpha)*_sign_e2+mv*pow(abs(_e1),alpha/(2-alpha))*_sign_e1); // SMC controller  
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current(motor_current);  // set current 
    
    std::cout << "_elbowangle : " <<_elbowangle << std::endl;
    std::cout << "motor_current : " <<motor_current << std::endl;
    std::cout << "adcValue : " << adc0Value_ << std::endl;    
    std::cout << "act_velocity : " << act_velocity << std::endl;  


    outputFile_ << std::fixed << std::setprecision(3) << _elbowangle << ' '<<  motor_current << ' ' <<  adc0Value_ << ' '<<act_velocity << ' '<<std::endl; 

}
