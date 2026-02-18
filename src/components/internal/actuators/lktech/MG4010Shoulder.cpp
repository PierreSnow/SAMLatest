#include "MG4010Shoulder.h"
#include <iostream>

MG4010Shoulder::MG4010Shoulder()
    :LKTechActuator("MG4010_Shoulder",
                    "can0",
                    3) // ID set to 3, needs to be set on the motor itself (look at Yaodonh's doc)
{
    _menu->set_description("MG4010 Shoulder");
    _menu->set_code("shoulder");
    _menu->add_item("cal", "Calibrate", [this](std::string) { calibrate(); });


    setLimits(-50., 50.); //to be decided
    setParamsEncoder(65536, 1.);
    setMaxVelocity(150.);

    // start();
}

void MG4010Shoulder::calibrate()
{
    printf("Manual calibration for MG4010 Shoulder. Please move the joint to the desired zero position.\n");
    setCurrent(0);
    
    printf("Auto-calibrating in 1 seconds...\n");
    std::this_thread::sleep_for(std::chrono::seconds(1));
    setEncoderZero();
    
    // Set the calibration flag so the program can continue
    LKTechActuator::setCalibrated();
    
    printf("Encoder zero set. Calibration done.\n");
}
