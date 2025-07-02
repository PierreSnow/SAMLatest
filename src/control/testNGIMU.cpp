#include "testNGIMU.h"
#include "utils/check_ptr.h"

TestNGIMU::TestNGIMU(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test NGIMU", 0.02)
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.torso_ngimu)) {
        throw std::runtime_error("Test NGIMU WIFI is missing components");
    }

    _menu->set_code("testngimu");
    _menu->set_description("Test NGIMU WIFI");
}

TestNGIMU::~TestNGIMU()
{
    stop_and_join();
}

bool TestNGIMU::setup()
{
    return true;
}

void TestNGIMU::cleanup()
{
}

void TestNGIMU::loop(double dt, clock::time_point time)
{
    float euler_external_IMU[3];
    robot_->sensors.torso_ngimu->get_euler(euler_external_IMU);
    printf("External IMU Euler angles: [%.2f, %.2f, %.2f]\n", euler_external_IMU[0], euler_external_IMU[1], euler_external_IMU[2]);
}
