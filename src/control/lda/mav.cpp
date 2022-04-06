#include "mav.h"
#include <filesystem>
#include <iostream>

MAV::MAV(std::shared_ptr<SAM::Components> robot, std::string username)
    : ThreadedLoop("MAV", .01)
    , _robot(robot)
    , _username(username)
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
    if (_robot->sensors.myoband) {
        if (!_robot->sensors.myoband->connected()) {
            std::cout << "pas de myoband connecté" << std::endl;
            return false;
        }
    } else {
        std::cout << "pas de myoband" << std::endl;
        return false;
    }

    //Initialize variables
    for(int i=0; i<NUMCHANNELS ; i++) {
        mean[i] = 0.;
        max[i] = 0.;
        min[i] = 999999.;
        realStd[i] = 0.;
    }

    // Save data in txt file
    std::string directory("./lda/");
    std::string suffix;
    int cnt_dir = 0;
    do {
        ++cnt_dir;
        suffix = "_" + std::to_string(cnt_dir) + "/";
    } while (std::filesystem::exists(directory + _username + suffix));
    std::filesystem::create_directories(directory + _username + suffix);
    std::string filename("mav.txt");
    _file = std::ofstream(directory + _username + suffix + filename);
    if (!_file.good()) {
        critical() << "Failed to open " << (directory + _username + suffix + filename);
        return false;
    }
    _file << std::scientific;

    std::cout << "Do strong mouvements !" << std::endl;
    
    return true;
}

void MAV::loop(double, clock::time_point time)
{
    double inputs[NUMCHANNELS];

    // get new input
    if (_robot->sensors.myoband) {
        if (_robot->sensors.myoband->connected()) {
            std::vector<int8_t> emgs = _robot->sensors.myoband->get_emgs();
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
