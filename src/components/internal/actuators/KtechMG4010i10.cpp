#include "KtechMG4010i10.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath> 

KtechMG4010i10::KtechMG4010i10() 
    :KtechActuator("elbow_Ktech_MG4010i10")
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
    set_params_technical((65536)/(360),360,10,0x142);
    
}