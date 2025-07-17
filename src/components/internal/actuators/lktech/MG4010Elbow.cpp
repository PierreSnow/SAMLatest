#include "MG4010Elbow.h"

MG4010Elbow::MG4010Elbow()
    :LKTechActuator("MG4010_Elbow",
                    "can0",
                    1)
{
    _menu->set_description("MG4010 Elbow");
    _menu->set_code("elbow");

    b_hasBrake_ = true;
    b_brakeInitStatus_ = true;
    setLimits(0., 90.);
    setParamsEncoder(65536, 1.);
    setMaxVelocity(40.);
}
