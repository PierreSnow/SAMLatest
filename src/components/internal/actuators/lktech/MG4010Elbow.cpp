#include "MG4010Elbow.h"

MG4010Elbow::MG4010Elbow()
    :LKTechActuator("MG4010_Elbow",
                    "can0",
                    2)
{
    _menu->set_description("MG4010 Elbow");
    _menu->set_code("elbow");
    _menu->add_item("cal", "Calibrate", [this](std::string) { calibrate(); });


    setLimits(-90., 30.);
    setParamsEncoder(65536, 1.);
    setGearRatio(36.0);
    setMaxVelocity(200.);

    // start();
}
void MG4010Elbow::calibrate()
{
    LKTechActuator::calibrate(15, -51, 1.0, 6000);
    //move_to(0, 30, true);
}
