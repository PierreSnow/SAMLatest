#include "characBowden.h"
#include "utils/log/log.h"
#include <iostream>

namespace CharacBowden {

CharacKtechActuator::CharacKtechActuator()
    :KtechMG4010i36()
{
    //init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M1);
    _menu->set_description("Bowden Cable Characterization ");
    _menu->set_code("CharacBowden");

    //set_params_technical((65536)/(360),360,36);
    //set_params_limits(-180., 180.);
    //set_params_technical(c_incsPerDeg, 100);
    //set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    //set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

SlaveMeasure::SlaveMeasure()
    : RoboClaw::RoboClaw()
{
    //init("/dev/ttyAMA0", B230400, c_address, RoboClaw::M2);
    //RC::RoboClaw roboclaw;  
    //init 
    //int32_t encoderPosition = roboclaw.read_encoder_position();
    //float SlaveAngle = static_cast<float>(encoderPosition)*360/(2048*4);      
    init("/dev/ttyACM0", 115200, 0x80, RC::RoboClaw::M1);
    set_encoder_position(0);    

    _menu->set_description("Measure Slave");
    _menu->set_code("SlavePosition");

    // Intrinsic angular limits are not relevant to coupled control
    //set_params_limits(-180, 180);
    // Actual encoder ratio is non-integer but Actuator class stores
    // it as unsigned int, so value is rounded to nearest integer
    //set_params_technical(static_cast<unsigned int>(c_incsPerDeg + 0.5), 100);
    //set_params_velocity(c_velKP, c_velKI, c_velKD, c_quadPulsesPerSecond);
    //set_params_position(c_posKP, c_posKI, c_posKD, 0, 0, -180, 180);
}

//
// "Shallow" methods ensure that command-line features do not result in unsafe behavior by ignoring actuator coupling
//

double SlaveMeasure::MeasurePosition()
{

    int32_t encoderPosition = RoboClaw::RoboClaw::read_encoder_position();
    float SlaveAngle = static_cast<float>(encoderPosition)*360/(2048*4);  

}


}
