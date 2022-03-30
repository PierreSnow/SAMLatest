#include "test.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include "ui/visual/ledstrip.h"
#include <iostream>
#include "algo/myocontrol.h"

Test::Test(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test", .25)
    , _robot(robot)
{
    if (!check_ptr(_robot->joints.hand_taska)) {
        throw std::runtime_error("Demo is missing components");
    }

    _menu->set_description("Test");
    _menu->set_code("test");
    _menu->add_item(_robot->joints.hand_taska->menu());
}

Test::~Test()
{
    stop_and_join();
}

bool Test::setup()
{
    // Record data in txt file
    std::string filename("test_taska");
    std::string suffix;
    int cnt_file = 0;
    std::string extension(".txt");
    do {
        ++cnt_file;
        suffix = "_" + std::to_string(cnt_file);
    } while (std::filesystem::exists(filename + suffix + extension));
    _file = std::ofstream(filename + suffix + extension);
    if (!_file.good()) {
        critical() << "Failed to open" << (filename + suffix + extension);
        return false;
    }
    _start_time = clock::now();
    return true;
}

void Test::loop(double, clock::time_point time)
{
    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();
    bool btn1 = _robot->btn1;
    bool btn2 = _robot->btn2;
    if (btn1 && !btn2) {
        _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION,1,6);
    } else if (!btn1 && btn2) {
        _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION,2,6);
    } else {
        _robot->joints.hand_taska->makeContraction(TaskaHand::STOP);
    }

    std::vector<std::byte> taska_info;
    taska_info = _robot->joints.hand_taska->getMotorCPU(13);
    int index_position = static_cast<std::uint8_t>(taska_info.at(7))+256*static_cast<std::uint8_t>(taska_info.at(8));
    int index_speed = static_cast<std::uint8_t>(taska_info.at(9))+256*static_cast<std::uint8_t>(taska_info.at(10));
    int index_amperage = static_cast<std::uint8_t>(taska_info.at(11))+256*static_cast<std::uint8_t>(taska_info.at(12));
    int thumb_position = 0;
    int thumb_speed = 0;
    int thumb_amperage =0;
    if (taska_info.size()>21) {
        thumb_position = static_cast<std::uint8_t>(taska_info.at(28))+256*static_cast<std::uint8_t>(taska_info.at(29));
        thumb_speed = static_cast<std::uint8_t>(taska_info.at(30))+256*static_cast<std::uint8_t>(taska_info.at(31));
        thumb_amperage = static_cast<std::uint8_t>(taska_info.at(32))+256*static_cast<std::uint8_t>(taska_info.at(33));
    }

    //SAVING DATA IN FILE
    _file << timeWithDelta << "\t" << index_position << "\t" << index_speed << "\t" << index_amperage << "\t" << thumb_position << "\t" << thumb_speed << "\t" << thumb_amperage << "\t" << btn1 << "\t" << btn2 << std::endl;
}

void Test::cleanup()
{
    _file.close();
}
