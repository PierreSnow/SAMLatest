#include "testBNO.h"
#include "utils/check_ptr.h"

TestBNO::TestBNO(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test BNO", 0.02)
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.bnoImu)) {
        throw std::runtime_error("Test BNO is missing components");
    }

    int port = 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    _menu->set_code("testbno");
    _menu->set_description("Test BNO055");
    _menu->add_item("reset", "Reset BNO", [this](std::string args) { robot_->sensors.bnoImu->resetDevice(args); });
    _menu->add_item("status", "Show calib status", [this](std::string) { robot_->sensors.bnoImu->showCalibStatus(); });
    _menu->add_item("ids", "Show device IDs", [this](std::string) { robot_->sensors.bnoImu->showDeviceIds(); });
    _menu->add_item("units", "Show units", [this](std::string) { robot_->sensors.bnoImu->showUnits(); });
    _menu->add_item("read", "Read register", [this](std::string arg) { robot_->sensors.bnoImu->readRegister(arg); });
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
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    printf("%.2f\t%.2f\t%.2f\t%.2f\n", quat[0], quat[1], quat[2], quat[3]);

    if (socket_.available()) {
        std::vector<std::byte> buf = socket_.receive();
        if (buf.size() == 6) {
            bool b1 = static_cast<int>(buf[0]),
                 b2 = static_cast<int>(buf[1]),
                 b3 = static_cast<int>(buf[2]),
                 b4 = static_cast<int>(buf[3]);
            int pot1 = static_cast<int>(buf[4]),
                pot2 = static_cast<int>(buf[5]);
            printf("%u\t%u\t%u\t%u\t%u\t%u",
                   b1, b2, b3, b4, pot1, pot2);
        } else {
            std::cout << "Received " << buf.size() << " bytes instead of 6" << std::endl;
        }
    }
    
}
