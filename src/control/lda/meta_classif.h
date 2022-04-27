#ifndef METACLASSIF_H
#define METACLASSIF_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include "ar.h"

/*#include "mav.h"
#include "thresholds.h"
#include "learn.h"*/

#define NUMCHANNELS 8
#define WINSIZE 256
#define WININC 64
#define NUMOFEXP 30

class MetaClassif : public ThreadedLoop
{
public:
    MetaClassif(std::shared_ptr<SAM::Components> robot);
    ~MetaClassif() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    /*std::unique_ptr<MAV> _mav;
    std::unique_ptr<Thresholds> _thresholds;
    std::unique_ptr<Learn> _learn;*/

private:
    void start_mav();
    void start_thresholds();
    void start_learning();

    //Features functions
    double extractRMS(double array[], int size); //RMS 
    int extractZC(double array[], int size); //Zero Crossing
    double extractWL(double array[], int size); //WL
    double extractSampEn(const double* data, unsigned int m, double r, unsigned int N, double sigma); //Sample Entropy
    std::vector<double> extractAR(const double* data, unsigned int N, unsigned int coeffNum); // Returns the coeffNum coefficients from raw data

    int _mode = 0;

    std::shared_ptr<SAM::Components> _robot;
    std::string _username;

    // MAV and thresholds
    std::array<double, NUMCHANNELS> mean;
    std::array<double, NUMCHANNELS> max;
    std::array<double, NUMCHANNELS> min;
    std::array<double, NUMCHANNELS> realStd;
    int counter;
    std::ofstream _file;
    double window[NUMCHANNELS][WINSIZE];    // moving window

    std::string _suffix;

    //Learn
    std::ofstream _learningRawFile;
    std::array<double,NUMCHANNELS> _thresMax;
    std::array<float,NUMCHANNELS> _tolerances;
    int _idLearning;
    int _idEvent;
    std::vector<int> currentLabels;
    std::vector<int> askedLabels;
    std::vector<int> idEvents;
    const int ARnum = 4; 
    std::array<int,NUMOFEXP> _shuffleExpLabels;
    std::vector<std::array<double, NUMCHANNELS>> _rawData;

    clock::time_point _start_time;
};

#endif // METACLASSIF_H