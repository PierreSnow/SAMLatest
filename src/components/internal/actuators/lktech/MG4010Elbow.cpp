#include "MG4010Elbow.h"

MG4010Elbow::MG4010Elbow()
    :LKTechWithBrake("MG4010_Elbow",
                     "can0",
                     1,
                     true)
{
    _menu->set_description("MG4010 Elbow");
    _menu->set_code("elbow");

    setLimits(0., 90.);
    setParamsEncoder(65536, 1.);
    setMaxVelocity(45.);

    start();
}
