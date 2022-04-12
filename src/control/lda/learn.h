#ifndef LEARN_H
#define LEARN_H

#include "sam/sam.h"
#include "mav.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include "ar.h"

#define NUMOFEXP 30

class Learn : public ThreadedLoop
{
public:
    Learn(std::shared_ptr<SAM::Components> robot, std::string username);
    ~Learn() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:

   //Features functions
    double extractRMS(double array[], int size); //RMS 
    int extractZC(double array[], int size); //Zero Crossing
    double extractWL(double array[], int size); //WL
    double extractSampEn(const double* data, unsigned int m, double r, unsigned int N, double sigma); //Sample Entropy
    std::vector<double> extractAR(const double* data, unsigned int N, unsigned int coeffNum); // Returns the coeffNum coefficients from raw data

    std::shared_ptr<SAM::Components> _robot;
    //Files data
    std::string _username;
    std::string _suffix;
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

#endif // LEARN_H