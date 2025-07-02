#include "testBNO.h"
#include "utils/check_ptr.h"

TestBNO::TestBNO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test BNO", 0.02)
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }

    _menu->set_code("testbno");
    _menu->set_description("Test BNO055");
    _menu->add_item("reset", "Reset BNO", [this](std::string args) { robot_->sensors.bnoImu->resetDevice(args); });
    _menu->add_item("status", "Show calib status", [this](std::string) { robot_->sensors.bnoImu->showCalibStatus(); });
    _menu->add_item("ids", "Show device IDs", [this](std::string) { robot_->sensors.bnoImu->showDeviceIds(); });
    _menu->add_item("units", "Show units", [this](std::string) { robot_->sensors.bnoImu->showUnits(); });
}

TestBNO::~TestBNO()
{
    stop_and_join();
}

bool TestBNO::setup()
{
    startTime_ = clock::now();

    return true;
}

void TestBNO::cleanup()
{
}

void TestBNO::loop(double dt, clock::time_point time)
{
    //double quat[4];
    double euler[3];
    //robot_->sensors.bnoImu->getQuat(quat);
    robot_->sensors.bnoImu->getEuler(euler);
    //printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);
    printf("x: %.2f\ty: %.2f\tz: %.2f\n", euler[0], euler[1], euler[2]);
}
