#include "learn.h"
#include <filesystem>
#include <iostream>

Learn::Learn(std::shared_ptr<SAM::Components> robot, std::string username)
    : ThreadedLoop("learn", .01)
    , _robot(robot)
    , _username(username)
{
    _menu->set_description("6 classes learning");
    _menu->set_code("learn");
}

Learn::~Learn()
{
    stop_and_join();
}

bool Learn::setup()
{   
    // Check for myoband
    if (_robot->sensors.myoband) {
        if (!_robot->sensors.myoband->connected()) {
            std::cout << "pas de myoband connecté" << std::endl;
            return false;
        }
    } else {
        std::cout << "pas de myoband" << std::endl;
        return false;
    }

    unsigned int totalFeatures = 0;
    totalFeatures = totalFeatures + NUMCHANNELS;
    totalFeatures = totalFeatures + NUMCHANNELS;
    totalFeatures = totalFeatures + NUMCHANNELS;
    totalFeatures = totalFeatures + NUMCHANNELS;
    const int ARnum = 4;
    totalFeatures = totalFeatures + ARnum * NUMCHANNELS;

        // Variables for experiments
        int activeLabelsCounter = 0;
        int restLabelsCounter = 0;
        const int activeLabelsCounts = 47;
        const int restLabelsCounts = 47;
        bool isActiveLabel = false;
        int indexOfExpLabels = 0;
        unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
        std::array<int,30> shuffleExpLabels {11,11,11,11,11,12,12,12,12,12,13,13,13,13,13,14,14,14,14,14,15,15,15,15,15,16,16,16,16,16} ;
        std::shuffle(shuffleExpLabels.begin(), shuffleExpLabels.end(), std::default_random_engine(seed)); //mélange les labels (4 de chaque)

        // Select last directory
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

        // Read learning files info
        int idLearningOld = 0;
        int totEventNb = 0;
        _learningInfoFile = std::ifstream(directory + _username + suffix + "/learningInfo.txt");
        if (_learningInfoFile.good()) {
            std::string number_string;
            std::getline(_learningInfoFile, number_string);
            idLearningOld = std::stoi(number_string);
            std::getline(_learningInfoFile, number_string);
            totEventNb = std::stoi(number_string);
            _learningInfoFile.close();
        }
        int idLearning = idLearningOld + 1;
        int idEvent = totEventNb;

        // Files variables
        _learningRawFile = std::ofstream(directory + _username + suffix + "/learningRaw" + std::to_string(idLearning) + ".txt"); // learning raw
        _learningRawFile = std::ofstream(directory + _username + suffix + "/learning" + std::to_string(idLearning) + ".txt");    // learning file (label, feature0, feature1, ..., featureN)

        // Classical variables for loop
        int askedLabel = 0;
        int oldAskedLabel = 0;
        int currentLabel = 0;
        int oldLabel = 0;

        for(int i=0; i<NUMCHANNELS ; i++)
            for(int j=0; j<WINSIZE; j++)
                window[i][j] = 0.;
        double featuresVector[totalFeatures];

        // Get mean, thresholds, and variance of each channel
        double mean[NUMCHANNELS];
        double variance[NUMCHANNELS];
        double thresMax[NUMCHANNELS];

        // Read mean and variance
        int idLearningOld = 0;
        int totEventNb = 0;
        std::ifstream mav_in = std::ifstream(directory + _username + suffix + "/mav.txt");
        if (!mav_in.good()) {
            critical("Error opening mean and variance file");
            return false;
        } else {
            std::string number_string;
            std::getline(_learningInfoFile, number_string);
            idLearningOld = std::stoi(number_string);
            std::getline(_learningInfoFile, number_string);
            totEventNb = std::stoi(number_string);
            _learningInfoFile.close();
        }

        char mavIn[100];
        strcpy(mavIn, directory);
        strcat(mavIn, "mav.txt");
        FILE* mav_in = fopen(mavIn,"r");
        if(mav_in == NULL) {
            printf("Error opening mean and variance file\n");
            return false;
        }
        int i = 0;
        while (!feof(mav_in)) {
            fscanf(mav_in,"%lf,%lf", &mean[i], &variance[i]);
            i++;
        }
        fclose(mav_in);

        // Read thresholds
        char thresInPath[100];
        strcpy(thresInPath, directory);
        strcat(thresInPath, "thresholds.txt");
        FILE* thresInFile = fopen(thresInPath,"r");
        if(thresInFile == NULL) {
            printf("Error opening threshold file\n");
            return false;
        }
        i = 0;
        while (!feof(thresInFile)) {
            fscanf(thresInFile,"%lf", &thresMax[i]);
            i++;
        }
        fclose(thresInFile);

        // Neon SmEn variables
        std::vector<float> tolerances(numChannels);
        for(int i=0; i<numChannels ; i++)
            tolerances[i] = 0.2 * variance[i];
        SampEnExtractor sm;
        sm.init_thread_pool(4);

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

void Learn::loop(double, clock::time_point time)
{

}

void Learn::cleanup()
{
    //SAVING DATA IN FILE
    for(int i=0; i<NUMCHANNELS; i++)
        _file << max[i] << std::endl;
    _file.close();
}
