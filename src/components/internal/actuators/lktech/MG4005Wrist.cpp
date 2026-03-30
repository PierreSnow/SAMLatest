#include "MG4005Wrist.h"

MG4005Wrist::MG4005Wrist()
    :LKTechActuator("can0",
                    1)
{
    _menu->set_description("MG4005 Wrist");
    _menu->set_code("wrist");
    //_menu->add_item("cal", "Calibrate", [this](std::string) { calibrate(); });

    // setLimits(-100., 100.);
    // setLimits(-10000, 10000.,2000); // For wrist, we set very large limits and rely on the control law to not exceed them (since wrist can rotate continuously in both directions)
    setParams(65536, true, 10);
    setMaxVelocity(1000.);
}

void MG4005Wrist::calibrate()
{
    printf("No calibration needed!");
    //LKTechActuator::calibrate(15, 0, 0.5, 20);
    //move_to(0, 30, true);
}