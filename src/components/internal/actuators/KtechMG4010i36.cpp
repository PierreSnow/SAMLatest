#include "KtechMG4010i36.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath> 

KtechMG4010i36::KtechMG4010i36() 
    :KtechActuator("elbow_Ktech_MG4010i36")


{
    set_params_technical((65536)/(360),360,36,1);
    
}
