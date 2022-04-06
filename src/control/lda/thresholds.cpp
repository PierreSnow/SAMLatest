#include "thresholds.h"
#include <filesystem>
#include <iostream>

Thresholds::Thresholds(std::shared_ptr<SAM::Components> robot, std::string username)
    : ThreadedLoop("thresholds", .01)
    , _robot(robot)
    , _username(username)
{
    _menu->set_description("Get thresholds values");
    _menu->set_code("thresholds");
}

Thresholds::~Thresholds()
{
    stop_and_join();
}

bool Thresholds::setup()
{   if (_robot->sensors.myoband) {
        if (!_robot->sensors.myoband->connected()) {
            std::cout << "pas de myoband connecté" << std::endl;
            return false;
        }
    } else {
        std::cout << "pas de myoband" << std::endl;
        return false;
    }

    // Goal : compute threshold for each channel -> ask subject to not move
    counter = 0;
    max = {0};

    for(int i=0; i<NUMCHANNELS ; i++)
        for(int j=0; j<WINSIZE; j++)
            window[i][j] = 0.;

    // Save data in txt file
    std::string directory("./lda/");
    std::string suffix;
    int cnt_dir = 0;
    do {
        ++cnt_dir;
        suffix = "_" + std::to_string(cnt_dir);
    } while (std::filesystem::exists(directory + _username + suffix));
    if (cnt_dir > 1) {
        cnt_dir--;
        suffix = "_" + std::to_string(cnt_dir);
    } else {
        critical() << "You must use mav before thresholds";
        return false;
    }
    std::string filename("/thresholds.txt");
    _file = std::ofstream(directory + _username + suffix + filename);
    if (!_file.good()) {
        critical() << "Failed to open " << (directory + _username + suffix + filename);
        return false;
    }
    _file << std::scientific;


    std::cout << "Do not move !" << std::endl;
    return true;
}

void Thresholds::loop(double, clock::time_point time)
{
    static std::array<double, NUMCHANNELS> inputs = {0};
    static std::array<double, NUMCHANNELS> currentRMS = {0};

    // Get EMG value
    if (_robot->sensors.myoband->connected()) {
        std::vector<int8_t> emgs = _robot->sensors.myoband->get_emgs();
        if (emgs.size() < 8)
            return;
        for (uint16_t i = 0; i < NUMCHANNELS; i++) {
            inputs[i]=emgs[i];
        }
    }

    // Fill window
    for(int i=0; i < NUMCHANNELS; i++)
        for (int j=0; j<(WINSIZE-1) ; j++)
            window[i][j] = window[i][j+1];  //Move all values to the left
    for(int i=0; i< NUMCHANNELS; i++)
        window[i][WINSIZE-1] = inputs[i]; //Fill the last place with the current value

    // Keep counter updated
    counter++;
    if(counter % WINSIZE == 0)
        counter = 0;

    /// Wait for window to have new winInc values
    if(counter % WININC == 0) {
        //Compute RMS
        for(int i=0; i<NUMCHANNELS ; i++) {
            double sumsquared;
            sumsquared = 0;
            for (int j = 0; j<WINSIZE; j++)
                sumsquared += window[i][j]*window[i][j];
            currentRMS[i] = sqrt((double(1)/WINSIZE)*(sumsquared));
            if(currentRMS[i] > max[i])
                max[i] = currentRMS[i]; //Get max RMS
        }
    }
}

void Thresholds::cleanup()
{
    //SAVING DATA IN FILE
    for(int i=0; i<NUMCHANNELS; i++)
        _file << max[i] << std::endl;
    _file.close();
}
