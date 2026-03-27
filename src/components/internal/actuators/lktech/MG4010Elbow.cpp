#include "MG4010Elbow.h"

MG4010Elbow::MG4010Elbow()
    :LKTechWithBrake("can0",
                     1,
                     false)
{
    _menu->set_description("MG4010 Elbow");
    _menu->set_code("elbow");

    setParams(65536, true, 10);
    setLimits(-30., 90., 49115);
    setMaxVelocity(80.);
}
