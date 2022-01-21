#include "moteur_test.h"

MoteurTest::MoteurTest()
    : ActuatorEPOS("Test Moteur")
{
    init("can0", 2);

    _menu->set_description("Moteur test");
    _menu->set_code("mot");
}
