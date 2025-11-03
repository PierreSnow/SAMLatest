#include "test.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include "ui/visual/ledstrip.h"

Test::Test(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test", 0.25)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.lkTechElbow, robot_->joints.bowden)) {
        throw std::runtime_error("Generic test is missing components");
    }

    _menu->set_description("Generic test control");
    _menu->set_code("test");
}

Test::~Test()
{
    stop_and_join();
}

bool Test::setup()
{
    cnt_ = 0;
    return true;
}

void Test::cleanup()
{
}

void Test::loop(double, clock::time_point time)
{
    switch (cnt_ % 4)
    {
        case 0:
            robot_->joints.lkTechElbow->setVelocity(10.);
            break;
        case 1:
            robot_->joints.bowden->setVelocity(10.);
            break;
        case 2:
            robot_->joints.lkTechElbow->setVelocity(-10.);
            break;
        case 3:
            robot_->joints.bowden->setVelocity(-10.);
            break;
        default:
            break;
    }

    cnt_++;
}
