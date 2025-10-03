#include "testNgimuWifi.h"
#include "utils/check_ptr.h"

TestNgimuWifi::TestNgimuWifi(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test NGIMU Wifi", 0.02)
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.torsoNgimu)) {
        throw std::runtime_error("Test NGIMU Wifi is missing components");
    }

    _menu->set_code("ngimuw");
    _menu->set_description("Test NGIMU Wifi");
}

TestNgimuWifi::~TestNgimuWifi()
{
    stop_and_join();
}

bool TestNgimuWifi::setup()
{
    int cnt = 0;
    while (cnt < 5 && !robot_->sensors.torsoNgimu->isConnected()) {
        cnt++;
        std::this_thread::sleep_for(std::chrono::seconds(1));
        std::cout << "Waited " << cnt << "s for NGIMU to wirelessly connect..." << std::endl;
    }
    if (!robot_->sensors.torsoNgimu->isConnected()) {
        std::cerr << "No connection yet" << std::endl;
        return false;
    } else {
        startTime_ = clock::now();
        return true;
    }
}

void TestNgimuWifi::cleanup()
{
}

void TestNgimuWifi::loop(double dt, clock::time_point time)
{
    double quat[4];
    robot_->sensors.torsoNgimu->getQuat(quat);
    printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);
}
