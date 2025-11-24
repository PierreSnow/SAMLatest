#include "MG4005Bowden.h"

MG4005Bowden::MG4005Bowden()
    :LKTechActuator("MG4005_Bowden",
                    "can0",
                    1)
{
    _menu->set_description("MG4005 Bowden");
    _menu->set_code("mgbowden");

    setLimits(-100., 100.);
    setParamsEncoder(65536, 10.);
    setMaxVelocity(80);

    start();
}
