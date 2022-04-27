#include "meta_classif.h"
#include <filesystem>
#include <iostream>
#include <random>

MetaClassif::MetaClassif(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("lda", 0.001)
    , _robot(robot)
    , _username("test")
{
    /*try {
        _mav = std::make_unique<MAV>(_robot, _username);
    } catch (std::exception&) {
    }
    try {
        _thresholds = std::make_unique<Thresholds>(_robot, _username);
    } catch (std::exception&) {
    }
    try {
        _learn = std::make_unique<Learn>(_robot, _username);
    } catch (std::exception&) {
    }
    _menu->add_submenu_from_user(_mav);
    _menu->add_submenu_from_user(_thresholds);
    _menu->add_submenu_from_user(_learn);*/

    _menu->set_description("Meta classif");
    _menu->set_code("lda");

    _menu->add_item("mav", "Get means and variance", [this](std::string) {this->start_mav();});
    _menu->add_item("thresholds", "Get thresholds values", [this](std::string) {this->start_thresholds();});
    _menu->add_item("learn", "6 classes learning", [this](std::string) {this->start_learning();});
}

MetaClassif::~MetaClassif()
{

}

bool MetaClassif::setup()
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

    std::string directory("./lda/");
    std::string filename("mav.txt");
    int cnt_dir = 0;
    counter = 0;
    for(int i=0; i<NUMCHANNELS ; i++)
        for(int j=0; j<WINSIZE; j++)
            window[i][j] = 0.;

    do {
        ++cnt_dir;
        _suffix = "_" + std::to_string(cnt_dir);
    } while (std::filesystem::exists(directory + _username + _suffix));

    switch (_mode)
    {
    case 1: //do mav
        //Initialize variables
        mean = {0.};
        max = {0.};
        min = {999999.};
        realStd = {0.};

        // Save data in txt file
        std::filesystem::create_directories(directory + _username + _suffix);
        filename = "/mav.txt";
        _file = std::ofstream(directory + _username + _suffix + filename);
        if (!_file.good()) {
            critical() << "Failed to open " << (directory + _username + _suffix + filename);
            return false;
        }
        _file << std::scientific;

        std::cout << "Do strong mouvements !" << std::endl;
        break;
    
    case 2: //do thresholds
        // Goal : compute threshold for each channel -> ask subject to not move
        max = {0};

        // Save data in txt file
        if (cnt_dir > 1) {
            cnt_dir--;
            _suffix = "_" + std::to_string(cnt_dir);
        } else {
            critical() << "You must use mav before thresholds";
            return false;
        }
        filename  = "/thresholds.txt";
        _file = std::ofstream(directory + _username + _suffix + filename);
        if (!_file.good()) {
            critical() << "Failed to open " << (directory + _username + _suffix + filename);
            return false;
        }
        _file << std::scientific;

        std::cout << "Do not move !" << std::endl;
        break;

    case 3: //do learning
    {
        // Variables for experiments
        unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
        _shuffleExpLabels = {11,11,11,11,11,12,12,12,12,12,13,13,13,13,13,14,14,14,14,14,15,15,15,15,15,16,16,16,16,16} ;
        std::shuffle(_shuffleExpLabels.begin(), _shuffleExpLabels.end(), std::default_random_engine(seed)); //mélange les labels (4 de chaque)

        // Select last directory
        if (cnt_dir > 1) {
            cnt_dir--;
            _suffix = "_" + std::to_string(cnt_dir);
        } else {
            critical() << "You must use mav and thresholds before learn";
            return false;
        }

        // Read learning files info
        if (std::filesystem::exists(directory + _username + _suffix + "/learningInfo.txt")) {
            std::ifstream learningInfoFile = std::ifstream(directory + _username + _suffix + "/learningInfo.txt");
            if (learningInfoFile.good()) {
                std::string number_string;
                std::getline(learningInfoFile, number_string);
                _idLearning = std::stoi(number_string) + 1;
                std::getline(learningInfoFile, number_string);
                _idEvent = std::stoi(number_string);
                learningInfoFile.close();
            }
        }

        // Read mean and variance
        //double mean[NUMCHANNELS];
        double variance[NUMCHANNELS];
        std::ifstream mav_in = std::ifstream(directory + _username + _suffix + "/mav.txt");
        if (!mav_in.good()) {
            critical("Error opening mean and variance file");
            return false;
        } else {
            std::string tmp_string;
            std::size_t index = 0;
            for (int i=0; i<NUMCHANNELS; i++) {
                std::getline(mav_in, tmp_string);
                index = tmp_string.find(',');
                if (index!=std::string::npos) {
                    //mean[i] = std::stod(tmp_string.substr(0,index));
                    variance[i] = std::stod(tmp_string.substr(index+1));
                }
            }
            mav_in.close();
        }

        // Read thresholds
        std::ifstream thresInFile = std::ifstream(directory + _username + _suffix + "/thresholds.txt");
        if (!thresInFile.good()) {
            critical("Error opening threshold file");
            return false;
        } else {
            std::string tmp_string;
            for (int i=0; i<NUMCHANNELS; i++) {
                std::getline(thresInFile, tmp_string);
                _thresMax[i] = std::stod(tmp_string);
            }
            thresInFile.close();
        }

        // Tolerances variables
        for(int i=0; i<NUMCHANNELS ; i++)
            _tolerances[i] = 0.2 * variance[i];

        // Files variables
        _learningRawFile = std::ofstream(directory + _username + _suffix + "/learningRaw" + std::to_string(_idLearning) + ".txt"); // learning raw (label, emgvalue1, ..., emgvalue8)
        _learningRawFile << std::scientific;

        std::cout << "Start learning..." << std::endl;
        _start_time = clock::now();
        break;
    }
    default:
        break;
    }
    
    return true;
}

void MetaClassif::loop(double, clock::time_point time)
{
    static std::array<double, NUMCHANNELS> inputs = {0};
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

    switch (_mode)
    {
    case 1: //do mav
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
        break;
    
    case 2: //do thresholds
    {
        static std::array<double, NUMCHANNELS> currentRMS = {0};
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
        break;
    }
    case 3: //do learning
    {
        // Classical variables for loop
        static int askedLabel = 0;
        static int oldAskedLabel = 0;
        static int currentLabel = 0;
        static int oldLabel = 0;
        static int activeLabelsCounter = 0;
        static int restLabelsCounter = 0;
        const int activeLabelsCounts = 47;
        const int restLabelsCounts = 47;
        static bool isActiveLabel = false;
        static int indexOfExpLabels = 0;
        static int WindowCounter = 0;
        float thresholdGain = 1.7;

        // Get EMG value
        static std::array<double, NUMCHANNELS> inputs = {0};
        if (_robot->sensors.myoband->connected()) {
            std::vector<int8_t> emgs = _robot->sensors.myoband->get_emgs();
            if (emgs.size() < 8)
                return;
            for (uint16_t i = 0; i < NUMCHANNELS; i++) {
                inputs[i]=emgs[i];
            }
        }

        _rawData.push_back(inputs);

        //Save raw data
        _learningRawFile << currentLabel;
        for(int i=0; i<NUMCHANNELS; i++)
            _learningRawFile << "," << inputs[i];
        _learningRawFile << std::endl;

        // Fill window
        for(int i=0; i < NUMCHANNELS; i++)
            for (int j=0; j<(WINSIZE-1) ; j++)
                window[i][j] = window[i][j+1];  //Move all values to the left
        for(int i=0; i< NUMCHANNELS; i++)
            window[i][WINSIZE-1] = inputs[i]; //Fill the last place with the current value

        /// Wait for window to have new winInc values (based on counter Myoband 1kHz)
        WindowCounter++;
        if(WindowCounter % WINSIZE == 0)
            WindowCounter = 0;
        
        if(WindowCounter % WININC == 0) { // Si la fenêtre s'est décalée de l'incrément
            // Choose labeling
            oldAskedLabel = askedLabel;

            // Special exp
            if(isActiveLabel) {
                if(activeLabelsCounter >= activeLabelsCounts) {
                    isActiveLabel = false;
                    askedLabel = 0;
                    //buzzer.makeNoise(Buzzer::TRIPLE_BUZZ);
                    activeLabelsCounter = 0;
                } else {
                    askedLabel = oldAskedLabel;
                    activeLabelsCounter++; // TO THINK !
                }
            } else {
                if(restLabelsCounter >= restLabelsCounts) {
                    if(indexOfExpLabels < NUMOFEXP) {
                        isActiveLabel = true;
                        askedLabel = _shuffleExpLabels[indexOfExpLabels++];
                        //buzzer.makeNoise(Buzzer::SHORT_BUZZ);
                        restLabelsCounter = 0;
                    } else {
                        stop();
                    }
                } else {
                    askedLabel = 0;
                    restLabelsCounter++;
                }
            }

            // Print class through console
            if(askedLabel != oldAskedLabel)
                std::cout << "class : " << askedLabel << " - " << indexOfExpLabels <<"/" << NUMOFEXP << std::endl;

            oldLabel = currentLabel;

            // Threshold filter on RMS
            double currentRMS[NUMCHANNELS];
            bool isDoingNothing = true;
            for(int i=0; i<NUMCHANNELS ; i++) {
                currentRMS[i] = extractRMS(window[i], WINSIZE);
                if(currentRMS[i] > thresholdGain*_thresMax[i])
                    isDoingNothing = false;
            }

            // Associate real label depending on rms activations
            oldLabel = currentLabel;
            if(isDoingNothing) {
                if(askedLabel == 0)
                    currentLabel = 0;
                else
                    currentLabel = -3;
            } else {
                if(askedLabel == 0)
                    currentLabel = oldLabel;
                else
                    currentLabel = askedLabel;
            }

            // Check if it's new event
            if(oldLabel <= 0 && currentLabel > 0)
                _idEvent++;

            askedLabels.push_back(askedLabel);
            currentLabels.push_back(currentLabel);
            idEvents.push_back(_idEvent);
        }

        break;
    }
    
    default:
        break;
    }
}

void MetaClassif::cleanup()
{
    switch (_mode)
    {
    case 1: //do mav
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
        break;
    
    case 2: //do thresholds
        //SAVING DATA IN FILE
        for(int i=0; i<NUMCHANNELS; i++)
            _file << max[i] << std::endl;
        _file.close();
        break;

    case 3: //do learning
    {
        _learningRawFile.close();
        std::cout << "Saving features..." << std::endl;
        std::ofstream learningFile = std::ofstream("./lda/" + _username + _suffix + "/learning" + std::to_string(_idLearning) + ".txt");    // learning file (label, feature0, feature1, ..., featureN)

        int totalFeatures = 4 * NUMCHANNELS + ARnum * NUMCHANNELS; // RMS + WL + ZC + SampEn + AR
        double featuresVector[totalFeatures] = {0};
        double window[NUMCHANNELS][WINSIZE] = {{0}};
        int beginIndex = 0;
        int loopCount = 0;
        while (beginIndex+WINSIZE<=_rawData.size()) { //Tant qu'on n'est pas à la fin du vecteur raw
            // Fill window
            for(int i=0; i < NUMCHANNELS; i++) {
                for (int j=0; j<WINSIZE; j++)
                    window[i][j] = _rawData[j+beginIndex][i];  //Move all values to the left
            }
            beginIndex += WININC; // Décaler la prochaine fenêtre

            // Features extraction
            std::vector<double> currentAR[NUMCHANNELS];
            for(int i=0; i<NUMCHANNELS; i++) {
                //RMS
                featuresVector[i] = extractRMS(window[i], WINSIZE);
                //WL
                featuresVector[i + NUMCHANNELS] = extractWL(window[i], WINSIZE);
                //SmEn
                featuresVector[i + 2*NUMCHANNELS] = extractSampEn(window[i], 2, _tolerances[i], WINSIZE, 1);
                //ZC
                featuresVector[i + 3*NUMCHANNELS] = extractZC(window[i], WINSIZE);
                //AR
                currentAR[i] = extractAR(window[i], WINSIZE, ARnum+1);
                for(unsigned int j=0; j<ARnum ; j++) {
                    featuresVector[4*NUMCHANNELS + i*ARnum + j] = currentAR[i][j];
                }
            }

            // Save labeled features
            learningFile << idEvents[loopCount] << "," << currentLabels[loopCount] << "," << askedLabels[loopCount] << std::scientific;
            learningFile.precision(10);
            for(unsigned int i=0; i<totalFeatures; ++i) {
                learningFile << "," << featuresVector[i];
            }
            learningFile << std::endl;

            loopCount++;
        }

        learningFile.close();

        // New info file
        std::ofstream newLearningInfoFile = std::ofstream("./lda/" + _username + _suffix + "/learningInfo.txt");    
        newLearningInfoFile << _idLearning << "\n" << _idEvent << std::endl;
        newLearningInfoFile.close();

        std::cout << "End of learning." << std::endl;
        break;
    }
    
    default:
        break;
    }
}

void MetaClassif::start_mav() {
    _mode = 1;
    start();
}

void MetaClassif::start_thresholds() {
    _mode = 2;
    start();
}

void MetaClassif::start_learning() {
    _mode = 3;
    start();
}

double MetaClassif::extractRMS(double array[], int size)
{
    int i;
    double sumsquared;
    double RMS;
    sumsquared = 0;
    for (i = 0; i < size; i++)
        sumsquared += array[i]*array[i];
    RMS = sqrt((double(1)/size)*(sumsquared));
    return RMS;
}

int MetaClassif::extractZC(double array[], int size)
{
    int zc = 0;
    for (int i = 1; i < size; i++) {
        if((array[i] > 0 && array[i-1] < 0) || (array[i] < 0 && array[i-1] > 0))
            ++zc;
    }
    return zc;
}

double MetaClassif::extractWL(double array[], int size)
{
    int i;
    double WL = 0.;
    for (i = 0; i < size-1; i++)
        WL += abs(array[i+1] - array[i]);
    return WL;
}

double MetaClassif::extractSampEn(const double* data, unsigned int m, double r, unsigned int N, double sigma)
{
    int Cm = 0, Cm1 = 0;
    double err = 0.0;

    err = sigma * r;
    const unsigned int testI = N - (m + 1) + 1;

    for(unsigned int i = 0; i < testI; ++i) {
        for (unsigned int j = i + 1; j < testI; ++j) {
            bool eq = true;
            //m - length series
            for (unsigned int k = 0; k < m; ++k) {
                if (abs(data[i+k] - data[j+k]) > err) {
                    eq = false;
                    break;
                }
            }
            if (eq) ++Cm;

            //m+1 - length series
            int k = m;
            if (eq && abs(data[i+k] - data[j+k]) <= err)
                ++Cm1;
        }
    }

    if (Cm > 0 && Cm1 > 0)
        return log((double)Cm / (double)Cm1);
    else
        return 0.0;
}

std::vector<double> MetaClassif::extractAR(const double* data, unsigned int N,unsigned int coeffNum)
{
    std::vector<double> result(coeffNum, 0.0);
    size_t maxorder = coeffNum;
    std::vector<double> dataVector(N, 0.0);
    for (size_t i = 0; i < N; i++) {
        dataVector[i] = data[i];
    }
    std::vector<double> params, sigma2e, gain, autocor;
    double mean;
    ar::burg_method(dataVector.begin(), dataVector.end(), mean, maxorder, back_inserter(params), back_inserter(sigma2e), back_inserter(gain), back_inserter(autocor), /* subtract mean?    */ false, /* output hierarchy? */ true);
    int startIndex = 0;
    for(unsigned int i=0; i<coeffNum ; ++i)
        startIndex++;
    startIndex++;

    for(unsigned int i=0; i<coeffNum; ++i)
        result[i] = params[startIndex + i];

    return result;
}