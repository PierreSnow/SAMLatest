#include "KtechMG4010i36id2.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath> 

KtechMG4010i36id2::KtechMG4010i36id2() 
    :KtechActuator("elbow_Ktech_MG4010i36id2")

{
    set_params_technical((65536)/(360),360,36,2);
    
}
