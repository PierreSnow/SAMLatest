#include "MG4010Test.h"

MG4010Test::MG4010Test()
    :LKTechActuator("MG4010_Test",
                    "can0",
                    2)
{
    _menu->set_description("MG4010 Test");
    _menu->set_code("mgtest");

    setLimits(-1800., 1800.);
    setParamsEncoder(65536, 1.);
    setMaxVelocity(300.);

    start();
}
