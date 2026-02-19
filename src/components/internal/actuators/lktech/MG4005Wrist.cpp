#include "MG4005Wrist.h"

MG4005Wrist::MG4005Wrist()
    :LKTechActuator("MG4005_Wrist",
                    "can0",
                    1)
{
    _menu->set_description("MG4005 Wrist");
    _menu->set_code("wrist");
    //_menu->add_item("cal", "Calibrate", [this](std::string) { calibrate(); });

    // setLimits(-100., 100.);
    setParamsEncoder(65536, 1.);
    setMaxVelocity(1000);
    setGearRatio(36.0);
    // start();
}

void MG4005Wrist::calibrate()
{
    printf("No calibration needed!");
    //LKTechActuator::calibrate(15, 0, 0.5, 20);
    //move_to(0, 30, true);
}