#include "test.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include <iostream>

Test::Test(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test", .25)
    , _robot(robot)
{

    _menu->set_description("Test");
    _menu->set_code("test");
}

Test::~Test()
{
    stop_and_join();
}

bool Test::setup()
{
    _start_time = clock::now();
    return true;
}

void Test::loop(double, clock::time_point time)
{
    _robot->sensors.optitrack->update();
    auto data = _robot->sensors.optitrack->get_last_data();
    std::cout << data.frameNumber << std::endl;
    std::cout << data.nRigidBodies << std::endl;
    for (auto& rb : data.rigidBodies) {
        printf("RB %d | pos=(%.3f, %.3f, %.3f)\n", rb.ID, rb.x, rb.y, rb.z);
    }
    //std::cout << _robot->sensors.treadmill->get_data_treadmill()["Time"] << std::endl;

}
