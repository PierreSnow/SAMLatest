#include "KtechMG8016Ei6.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath> 

KtechMG8016Ei6::KtechMG8016Ei6()
    :KtechActuator("elbow_Ktech_MG8016Ei6")
    //, _name(name)
    //, _connected(true)
    //, _calibrated(false)
    //, _incs_per_deg(0)  不可访问
    //, _acc(0)
    //, _canSocket("can0") // 初始化 CAN socket
    //, _motor_id(1)  // 初始化 motor_id-
    //, _cob_id(0x141) // 计算 cob_id
    //, tenthRev(0)
    //, prevDeg(0)
    //, currentDeg(0)

{
    set_params_technical((65536)/(360),360,6);
    
}

double KtechMG8016Ei6::set_current_safe(double ma)
{
    if (std::abs(ma) <= current_max_)
    {
        return current_ = KtechActuator::set_current(ma);
    }
    else
    {
        std::cout << "Current limit exceeded! Current command not sent : "<< ma << " mA"  << std::endl;
        return current_;
    }
}