#include "testNgimu.h"
#include "utils/check_ptr.h"

TestNgimu::TestNgimu(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test NGIMU", 0.02)
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.ng_imu)) {
        throw std::runtime_error("Test NGIMU is missing components");
    }

    _menu->set_code("ngimu");
    _menu->set_description("Test internal NGIMU");
    _menu->add_item("blink", "Make device blink", [this](std::string) { robot_->sensors.ng_imu->send_command_identify(); });
    _menu->add_item("init", "Initialize", [this](std::string) { robot_->sensors.ng_imu->send_command_algorithm_init(); });
    _menu->add_item("serial", "Get serial number", [this](std::string) { robot_->sensors.ng_imu->send_command_serial_number(); });
}

TestNgimu::~TestNgimu()
{
    stop_and_join();
}

bool TestNgimu::setup()
{
    return true;
}

void TestNgimu::cleanup()
{
}

void TestNgimu::loop(double dt, clock::time_point time)
{
    double quat[4];
    robot_->sensors.ng_imu->get_quat(quat);
    printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);
}
