#include "MG4010Elbow.h"

MG4010Elbow::MG4010Elbow()
    :LKTechActuator("MG4010_Elbow",
                    "can0",
                    2)
{
    _menu->set_description("MG4010 Elbow");
    _menu->set_code("elbow");

    setLimits(-100., 100.);
    setParamsEncoder(65536, 10.);
}
