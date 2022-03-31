#include "mav.h"
#include <filesystem>
#include <iostream>

MAV::MAV(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("MAV", .01)
    , _robot(robot)
{
    _menu->set_description("Get means and variance");
    _menu->set_code("mav");
}

MAV::~MAV()
{
    stop_and_join();
}

bool MAV::setup()
{
    //Initialize variables
    username = "test";
    int counter = 0;
    for(int i=0; i<NUMCHANNELS ; i++) {
        mean[i] = 0.;
        max[i] = 0.;
        min[i] = 999999.;
        realStd[i] = 0.;
    }

    // Save data in txt file
    std::string directory("lda/");
    std::string filename("/mav");
    std::string suffix;
    int cnt_file = 0;
    std::string extension(".txt");
    do {
        ++cnt_file;
        suffix = "_" + std::to_string(cnt_file);
    } while (std::filesystem::exists(directory + username + filename + suffix + extension));
    _file = std::ofstream(directory + username + filename + suffix + extension);
    if (!_file.good()) {
        critical() << "Failed to open" << (filename + suffix + extension);
        return false;
    }
    _file << std::scientific;

    std::cout << "Do strong mouvements !" << std::endl;
    _start_time = clock::now();
    
    return true;
}

void MAV::loop(double, clock::time_point time)
{
    //double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();
    double inputs[NUMCHANNELS];

    // get new input
    if (_robot->sensors.myoband) {
        if (_robot->sensors.myoband->connected()) {
            std::vector<int32_t> emgs = _robot->sensors.myoband->get_emgs();
            if (emgs.size() < 8)
                return;
            for (uint16_t i = 0; i < NUMCHANNELS; i++) {
                inputs[i]=emgs[i];
            }
        }
    }
    counter++;

    // Compute real Var
    for(int i=0 ; i<NUMCHANNELS ; i++)
        realStd[i] += inputs[i];

    // Get mean, max and min
    for(int i=0; i<NUMCHANNELS ; i++) {
        mean[i] += inputs[i];
        if(inputs[i] > max[i])
            max[i] = inputs[i];
        if(inputs[i] < min[i])
            min[i] = inputs[i];
    }
 
}

void MAV::cleanup()
{
    // Compute mean and variance
    for(int i=0; i<NUMCHANNELS ; i++) {
        mean[i] = mean[i] / counter;
        // realStd[i] = sqrt((realStd[i] - mean[i]) * (realStd[i] - mean[i]) / counter); // real std
        realStd[i] = (max[i] - min[i]); // hack std
    }

    //SAVING DATA IN FILE
    for(int i=0; i<NUMCHANNELS; i++)
        _file << mean[i] << "," << realStd[i] << std::endl;
    _file.close();
}
