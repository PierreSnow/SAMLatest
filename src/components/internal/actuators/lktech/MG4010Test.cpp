#include "MG4010Test.h"

MG4010Test::MG4010Test()
    :LKTechActuator("can0",
                    2)
{
    _menu->set_description("MG4010 Test");
    _menu->set_code("mgtest");

    setParams(65536, false, 36);
    setLimits(0., 180.);
    setMaxVelocity(80.);
}
