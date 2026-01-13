#include "test.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include "ui/visual/ledstrip.h"

Test::Test(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test", 0.05)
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
    robot_->joints.lkTechElbow->setEncoderZero();
    robot_->joints.bowden->setEncoderZero();
    return true;
}

void Test::cleanup()
{
    robot_->joints.lkTechElbow->release();
    robot_->joints.bowden->release();
}

void Test::loop(double, clock::time_point time)
{
    switch (cnt_ % 20) {
        case 0:
            robot_->joints.lkTechElbow->setVelocity(40.);  // 10 steps * 50ms * 40°/s = 20°
            robot_->joints.bowden->setVelocity(90.);       //                   90°/s = 45°
            break;
        case 10:
            robot_->joints.lkTechElbow->setVelocity(-40.);
            robot_->joints.bowden->setVelocity(-90.);
            break;
        default:
            break;
    }
    std::cout << robot_->joints.lkTechElbow->getPosition() << " | ";
    std::cout << robot_->joints.bowden->getPosition() << std::endl;

    cnt_++;
}
