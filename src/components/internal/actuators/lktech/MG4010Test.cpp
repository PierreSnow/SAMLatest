#include "MG4010Test.h"

MG4010Test::MG4010Test()
    :LKTechActuator("can0",
                    2)
{
    _menu->set_description("MG4010 Test");
    _menu->set_code("mgtest");
}
