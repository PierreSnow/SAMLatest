#include "test.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include "ui/visual/ledstrip.h"

Test::Test(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test", 0.05)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.lk1, robot_->joints.lk2)) {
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
    robot_->joints.lk1->setZero();
    robot_->joints.lk2->setZero();
    return true;
}

void Test::cleanup()
{
    robot_->joints.lk1->release();
    robot_->joints.lk2->release();
}

void Test::loop(double, clock::time_point time)
{
    switch (cnt_ % 20) {
        case 0:
            robot_->joints.lk1->setVelocity(40.);  // 10 steps * 50ms * 40°/s = 20°
            robot_->joints.lk2->setVelocity(90.);  //                   90°/s = 45°
            break;
        case 10:
            robot_->joints.lk1->setVelocity(-40.);
            robot_->joints.lk2->setVelocity(-90.);
            break;
        default:
            break;
    }
    std::cout << robot_->joints.lk1->getPosition() << " | ";
    std::cout << robot_->joints.lk2->getPosition() << std::endl;

    cnt_++;
}
