#include "saveData.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include "testAdc.h"

SaveData::SaveData(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Save Data", 0.01)
    , robot_(robot)
{
    if (!check_ptr(robot_)) {
        throw std::runtime_error("New Control is missing components");
    }

    _menu->set_code("save");
    _menu->set_description("Save Data");
}

SaveData::~SaveData()
{
    stop_and_join();
}

bool SaveData::setup()
{
    std::string _filename("data");
    std::string suffix;

    int cnt = 0;
    std::string extension(".txt");
    do {
        ++cnt;
        suffix = "_" + std::to_string(cnt);
    } while (std::filesystem::exists(_filename + suffix + extension));

    _file = std::ofstream(_filename + suffix + extension);
    if (!_file.good()) {
        critical() << "Failed to open" << (_filename + suffix + extension);
        return false;
    }
    // _need_to_write_header = true;
    // _start_time = clock::now();

    return true;
}

void SaveData::cleanup()
{
    _file.close();
}

void SaveData::loop(double dt, clock::time_point time)
{
    
}
