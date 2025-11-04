#include "moteur_test.h"

#include <iostream>
#include <ostream>

MoteurTest::MoteurTest()
    : ActuatorEPOS("Test Moteur")
{
    std::cout << "Test Moteur Test" << std::endl;
    init("can1", 2);
    std::cout << "Test Moteur Test end" << std::endl;

    _menu->set_description("Test Moteur");
    _menu->set_code("mot");
}
