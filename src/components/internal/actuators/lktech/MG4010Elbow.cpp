#include "MG4010Elbow.h"

MG4010Elbow::MG4010Elbow()
    :LKTechActuator("can0",
                    2)
{
    _menu->set_description("MG4010 Elbow");
    _menu->set_code("elbow");
    _menu->add_item("cal", "Calibrate", [this](std::string) { calibrate(); });


    // setLimits(-90., 40.);

    setParams(65536, true, 36);
    setLimits(-20., 90., 49115); // 49115 this value needs to correspond to -90° for the elbow, and is found by trial and error (moving elbow to -90° position and reading encoder value)
    setMaxVelocity(200.);

    // start();s
}
void MG4010Elbow::calibrate()
{
    LKTechActuator::calibrate(-15, 43, 1.0, 6000);
    //move_to(0, 30, true);
}
