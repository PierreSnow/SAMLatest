#include "thresholds.h"
#include <filesystem>
#include <iostream>

Thresholds::Thresholds(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("thresholds", .01)
    , _robot(robot)
{
    _menu->set_description("Get thresholds values");
    _menu->set_code("thresholds");
}

Thresholds::~Thresholds()
{
    stop_and_join();
}

bool Thresholds::setup()
{    if (_robot->sensors.myoband) {
        if (!_robot->sensors.myoband->connected()) {
            return false;
        }
    } else {
        return false;
    }

    // Goal : compute threshold for each channel -> ask subject to not move
    counter = 0;
    max = {0};

    for(int i=0; i<NUMCHANNELS ; i++)
        for(int j=0; j<WINSIZE; j++)
            window[i][j] = 0.;

    // Save data in txt file
    std::string directory("lda/");
    std::string filename("/thresholds");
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

    std::cout << "Do not move !" << std::endl;
    _start_time = clock::now();
    return true;
}

void Thresholds::loop(double, clock::time_point time)
{
    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();
    static std::array<double, NUMCHANNELS> inputs = {0};
    static std::array<double, NUMCHANNELS> currentRMS = {0};

    // Get EMG value
    if (_robot->sensors.myoband->connected()) {
        std::vector<int32_t> emgs = _robot->sensors.myoband->get_emgs();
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
            double RMS = 0;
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
